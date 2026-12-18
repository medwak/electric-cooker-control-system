"""Cooker controller: state machine, PID regulation and safety supervision."""

from __future__ import annotations

import enum
import logging
import time
from dataclasses import dataclass, field

from .hal import Hardware
from .pid import PID
from .programs import PROGRAMS, Program

log = logging.getLogger("cookerctl")


class State(enum.Enum):
    IDLE = "idle"
    HEATING = "heating"      # climbing to the stage target
    HOLDING = "holding"      # at target, timer running
    DONE = "done"
    FAULT = "fault"


class Fault(enum.Enum):
    NONE = "none"
    SENSOR = "sensor failure"
    OVER_TEMP_PLATE = "plate over-temperature"
    OVER_TEMP_POT = "pot over-temperature"
    HW_CUTOUT = "hardware thermal cutout tripped"
    NO_POT = "pot removed for too long"
    NO_RESPONSE = "no temperature rise (element/sensor failure)"
    MAX_RUNTIME = "maximum continuous runtime exceeded"


@dataclass
class Limits:
    max_plate_c: float = 320.0
    max_pot_c: float = 215.0
    max_target_c: float = 200.0
    no_pot_timeout_s: float = 60.0      # pot lifted this long while cooking => fault
    no_response_s: float = 180.0        # full power this long with < 2 C rise => fault
    max_runtime_s: float = 6 * 3600.0
    sensor_fail_limit: int = 3          # consecutive bad reads before faulting


@dataclass
class Status:
    state: State = State.IDLE
    fault: Fault = Fault.NONE
    program: str | None = None
    stage: str | None = None
    target_c: float = 0.0
    pot_c: float = 0.0
    plate_c: float = 0.0
    duty: float = 0.0
    stage_remaining_s: float | None = None
    elapsed_s: float = 0.0


class CookerController:
    """Call `step(dt)` periodically (e.g. every 0.2-1 s)."""

    def __init__(self, hw: Hardware, limits: Limits | None = None,
                 clock=time.monotonic):
        self.hw = hw
        self.limits = limits or Limits()
        self._clock = clock
        # Outer loop regulates heater duty from pot temperature; the plate
        # temperature is separately capped so the element can't run away.
        self.pid = PID(kp=0.25, ki=0.004, kd=0.0, out_min=0.0, out_max=1.0)
        self.plate_pid = PID(kp=0.1, ki=0.0, kd=0.0, out_min=0.0, out_max=1.0)
        self.s = Status()
        self._program: Program | None = None
        self._stage_idx = 0
        self._stage_time = 0.0
        self._bad_reads = 0
        self._full_power_time = 0.0
        self._full_power_start_temp = 0.0
        self._no_pot_time = 0.0

    # ------------------------------------------------------------------ API
    def start_program(self, name: str) -> None:
        if name not in PROGRAMS:
            raise KeyError(f"unknown program {name!r}; choose from {sorted(PROGRAMS)}")
        self._begin(PROGRAMS[name])

    def start_manual(self, target_c: float, minutes: float | None = None) -> None:
        """Hold a fixed temperature, optionally for a limited time."""
        if not 30 <= target_c <= self.limits.max_target_c:
            raise ValueError(f"target must be 30..{self.limits.max_target_c} C")
        from .programs import Stage
        stage = Stage("manual", target_c, (minutes or 0) * 60)
        self._begin(Program("manual", "Manual temperature", (stage,)))

    def stop(self) -> None:
        self._heater(0.0)
        if self.s.state is not State.FAULT:
            self.s = Status(state=State.IDLE)
        self._program = None

    def reset_fault(self) -> None:
        """Clear a latched fault. Refused if a hardware cutout is still open."""
        if self.s.state is not State.FAULT:
            return
        if self.hw.hw_cutout_tripped():
            raise RuntimeError("hardware cutout still open - replace/reset the thermal fuse")
        self.s = Status(state=State.IDLE)
        self._bad_reads = 0

    # ------------------------------------------------------------- internals
    def _begin(self, program: Program) -> None:
        if self.s.state is State.FAULT:
            raise RuntimeError(f"cannot start: fault active ({self.s.fault.value})")
        if not self.hw.pot_present():
            raise RuntimeError("cannot start: no pot detected on the plate")
        self._program = program
        self._stage_idx = 0
        self._stage_time = 0.0
        self.pid.reset()
        self._full_power_time = 0.0
        self._no_pot_time = 0.0
        self.s = Status(state=State.HEATING, program=program.name)
        self._enter_stage()
        log.info("program %s started", program.name)

    def _enter_stage(self) -> None:
        stage = self._program.stages[self._stage_idx]
        self.s.stage = stage.name
        self.s.target_c = min(stage.target_c, self.limits.max_target_c)
        self.s.state = State.HEATING
        self._stage_time = 0.0
        self._full_power_time = 0.0

    def _heater(self, duty: float) -> None:
        self.s.duty = duty
        self.hw.set_heater_duty(duty)

    def _trip(self, fault: Fault) -> None:
        self._heater(0.0)
        self.s.state = State.FAULT
        self.s.fault = fault
        self._program = None
        log.error("FAULT: %s", fault.value)
        try:
            self.hw.beep(3)
        except Exception:  # noqa: BLE001 - never let the buzzer mask a fault
            pass

    def _read(self):
        try:
            pot = self.hw.read_pot_temp()
            plate = self.hw.read_plate_temp()
        except IOError:
            self._bad_reads += 1
            return None
        # Physical plausibility check (open/short PT100 reads wildly).
        if not (-20.0 < pot < 400.0 and -20.0 < plate < 600.0):
            self._bad_reads += 1
            return None
        self._bad_reads = 0
        return pot, plate

    def _safety_ok(self, pot: float, plate: float, dt: float) -> bool:
        lim = self.limits
        if self.hw.hw_cutout_tripped():
            self._trip(Fault.HW_CUTOUT); return False
        if plate > lim.max_plate_c:
            self._trip(Fault.OVER_TEMP_PLATE); return False
        if pot > lim.max_pot_c:
            self._trip(Fault.OVER_TEMP_POT); return False
        if self._no_pot_time > lim.no_pot_timeout_s:
            self._trip(Fault.NO_POT); return False
        if self.s.elapsed_s > lim.max_runtime_s:
            self._trip(Fault.MAX_RUNTIME); return False
        if self.s.duty >= 0.99:
            if self._full_power_time == 0.0:
                self._full_power_start_temp = pot
            self._full_power_time += dt
            if (self._full_power_time > lim.no_response_s and
                    pot - self._full_power_start_temp < 2.0 and plate < 60.0):
                self._trip(Fault.NO_RESPONSE); return False
        else:
            self._full_power_time = 0.0
        return True

    @property
    def in_final_hold(self) -> bool:
        """True when holding the last, open-ended stage (e.g. keep-warm)."""
        return (self._program is not None and self.s.state is State.HOLDING
                and self._stage_idx == len(self._program.stages) - 1
                and self._program.stages[-1].duration_s == 0)

    # ----------------------------------------------------------------- loop
    def step(self, dt: float) -> Status:
        """Advance the controller by dt seconds and return the new status."""
        if self.s.state is State.FAULT:
            self._heater(0.0)
            return self.s

        reading = self._read()
        if reading is None:
            if self._bad_reads >= self.limits.sensor_fail_limit:
                self._trip(Fault.SENSOR)
            else:
                self._heater(0.0)   # fail safe while the reading is uncertain
            return self.s
        pot, plate = reading
        self.s.pot_c, self.s.plate_c = pot, plate

        if self.s.state in (State.IDLE, State.DONE):
            self._heater(0.0)
            # Still supervise hardware cutout/overtemp while idle (cooling down).
            self._safety_ok(pot, plate, dt)
            return self.s

        self.s.elapsed_s += dt
        pot_here = self.hw.pot_present()
        self._no_pot_time = 0.0 if pot_here else self._no_pot_time + dt
        if not self._safety_ok(pot, plate, dt):
            return self.s

        if not pot_here:
            # Pot lifted mid-cook: pause heating and the stage timer.
            self.pid.reset()
            self._heater(0.0)
            return self.s

        stage = self._program.stages[self._stage_idx]
        target = self.s.target_c

        duty = self.pid.update(target, pot, dt)
        # Plate cap: never let the element surface exceed target + 120 C (or max).
        plate_cap = min(self.limits.max_plate_c - 20.0, target + 120.0)
        if plate > plate_cap:
            duty = 0.0
        elif plate > plate_cap - 15.0:
            duty = min(duty, self.plate_pid.update(plate_cap, plate, dt))
        self._heater(duty)

        # State transitions
        if self.s.state is State.HEATING and pot >= target - 1.5:
            self.s.state = State.HOLDING
            self._stage_time = 0.0
            self.hw.beep(1)
        if self.s.state is State.HOLDING:
            self._stage_time += dt
            if stage.duration_s > 0:
                self.s.stage_remaining_s = max(0.0, stage.duration_s - self._stage_time)
                if self._stage_time >= stage.duration_s:
                    self._next_stage()
            else:
                self.s.stage_remaining_s = None
        return self.s

    def _next_stage(self) -> None:
        self._stage_idx += 1
        if self._stage_idx >= len(self._program.stages):
            self._heater(0.0)
            self.s.state = State.DONE
            self.s.stage_remaining_s = None
            self.hw.beep(2)
            log.info("program complete")
        else:
            self.pid.reset()
            self._enter_stage()
            self.hw.beep(1)

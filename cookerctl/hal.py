"""Hardware abstraction layer.

Two implementations:
  * SimulatedHardware - physics model of a hotplate + pot, no hardware needed.
  * RaspberryPiHardware - SSR via GPIO, MAX31865 (PT100) over SPI, buttons,
    buzzer and a hardware over-temperature cutout input.
"""

from __future__ import annotations

import abc
import math
import random
import time


class Hardware(abc.ABC):
    """Everything the controller needs from the outside world."""

    @abc.abstractmethod
    def read_pot_temp(self) -> float:
        """Pot/plate temperature in C. Raise IOError on sensor failure."""

    @abc.abstractmethod
    def read_plate_temp(self) -> float:
        """Heating element surface temperature in C. Raise IOError on failure."""

    @abc.abstractmethod
    def set_heater_duty(self, duty: float) -> None:
        """Heater power 0.0..1.0 (applied by time-proportioning)."""

    @abc.abstractmethod
    def hw_cutout_tripped(self) -> bool:
        """True if the independent thermal fuse / cutout has opened."""

    @abc.abstractmethod
    def pot_present(self) -> bool:
        """True if a pot is detected on the plate."""

    @abc.abstractmethod
    def beep(self, n: int = 1) -> None: ...

    def tick(self, dt: float) -> None:
        """Advance time (simulation only)."""

    def close(self) -> None:
        self.set_heater_duty(0.0)


# --------------------------------------------------------------------------
# Simulation
# --------------------------------------------------------------------------
class SimulatedHardware(Hardware):
    """Lumped-capacitance model: element -> plate -> pot/contents -> ambient."""

    AMBIENT = 22.0

    def __init__(self, power_w: float = 1500.0, pot_mass_kg: float = 1.5,
                 pot_present: bool = True, noise: float = 0.1, seed: int | None = 1):
        self.power_w = power_w
        self._duty = 0.0
        self._pot_present = pot_present
        self._noise = noise
        self._rng = random.Random(seed)
        self.plate_c = self.AMBIENT
        self.pot_c = self.AMBIENT
        self.heat_cap_plate = 600.0                       # J/K
        self.heat_cap_pot = pot_mass_kg * 4186.0 + 400.0  # water + steel
        self.k_plate_pot = 25.0                           # W/K
        self.k_plate_air = 1.2
        self.k_pot_air = 1.5
        self.sensor_fail = False
        self.cutout = False
        self.boil_dry = False
        self.beeps = 0

    # -- fault injection helpers for tests/demo
    def inject_sensor_failure(self) -> None:
        self.sensor_fail = True

    def remove_pot(self) -> None:
        self._pot_present = False

    def place_pot(self) -> None:
        self._pot_present = True

    # -- Hardware API
    def read_pot_temp(self) -> float:
        if self.sensor_fail:
            raise IOError("pot sensor disconnected")
        return self.pot_c + self._rng.gauss(0, self._noise)

    def read_plate_temp(self) -> float:
        if self.sensor_fail:
            raise IOError("plate sensor disconnected")
        return self.plate_c + self._rng.gauss(0, self._noise)

    def set_heater_duty(self, duty: float) -> None:
        self._duty = 0.0 if self.cutout else max(0.0, min(1.0, duty))

    def hw_cutout_tripped(self) -> bool:
        return self.cutout

    def pot_present(self) -> bool:
        return self._pot_present

    def beep(self, n: int = 1) -> None:
        self.beeps += n

    def tick(self, dt: float) -> None:
        # Sub-step for numerical stability.
        steps = max(1, int(dt / 0.25))
        h = dt / steps
        for _ in range(steps):
            q_in = self.power_w * self._duty
            if self._pot_present:
                q_pp = self.k_plate_pot * (self.plate_c - self.pot_c)
                q_pot_loss = self.k_pot_air * (self.pot_c - self.AMBIENT)
                # Water cannot exceed ~100 C; excess goes into steam.
                dT_pot = (q_pp - q_pot_loss) * h / self.heat_cap_pot
                if self.pot_c >= 100.0 and dT_pot > 0:
                    dT_pot = 0.0
                self.pot_c += dT_pot
            else:
                q_pp = 0.0
                self.pot_c += -self.k_pot_air * (self.pot_c - self.AMBIENT) * h / self.heat_cap_pot
            q_plate_air = self.k_plate_air * (self.plate_c - self.AMBIENT)
            self.plate_c += (q_in - q_pp - q_plate_air) * h / self.heat_cap_plate
            if self.plate_c > 450.0:       # model of the thermal fuse
                self.cutout = True
                self._duty = 0.0


# --------------------------------------------------------------------------
# Raspberry Pi
# --------------------------------------------------------------------------
class RaspberryPiHardware(Hardware):
    """Real hardware. Pin numbers are BCM. Adjust to your wiring.

    Wiring (suggested):
      GPIO18 -> SSR control (zero-cross SSR, 25A+) for the element
      GPIO23 -> buzzer
      GPIO24 <- thermal fuse monitor (HIGH = fuse OK, LOW = opened)
      GPIO25 <- pot detect (reed switch / load cell comparator, HIGH = pot present)
      SPI0 CE0 -> MAX31865 + PT100 on the pot contact plate
      SPI0 CE1 -> MAX31865 + PT100 on the element plate
    Requires: gpiozero, spidev (pip install gpiozero spidev)
    """

    SSR_PIN, BUZZER_PIN, FUSE_PIN, POT_PIN = 18, 23, 24, 25

    def __init__(self, window_s: float = 2.0):
        from gpiozero import DigitalInputDevice, DigitalOutputDevice  # lazy import
        import spidev

        self._ssr = DigitalOutputDevice(self.SSR_PIN, initial_value=False)
        self._buzzer = DigitalOutputDevice(self.BUZZER_PIN, initial_value=False)
        self._fuse = DigitalInputDevice(self.FUSE_PIN, pull_up=False)
        self._pot = DigitalInputDevice(self.POT_PIN, pull_up=False)
        self._spi = []
        for cs in (0, 1):
            dev = spidev.SpiDev()
            dev.open(0, cs)
            dev.max_speed_hz = 500_000
            dev.mode = 0b01
            dev.xfer2([0x80, 0xA2])  # config: bias on, auto convert, 3-wire off, 50 Hz
            self._spi.append(dev)
        self._window = window_s
        self._duty = 0.0
        self._t0 = time.monotonic()

    def _read_pt100(self, dev) -> float:
        # Registers 0x01..0x07: RTD msb/lsb, high/low fault thresholds, fault status.
        raw = dev.xfer2([0x01] + [0] * 7)[1:]
        rtd_msb, rtd_lsb, fault = raw[0], raw[1], raw[-1]
        if rtd_lsb & 0x01 or fault:
            raise IOError("MAX31865 fault")
        adc = ((rtd_msb << 8) | rtd_lsb) >> 1
        r = adc * 430.0 / 32768.0           # 430 ohm reference resistor
        # Callendar-Van Dusen, T >= 0 C
        a, b, r0 = 3.9083e-3, -5.775e-7, 100.0
        return (-a + math.sqrt(a * a - 4 * b * (1 - r / r0))) / (2 * b)

    def read_pot_temp(self) -> float:
        return self._read_pt100(self._spi[0])

    def read_plate_temp(self) -> float:
        return self._read_pt100(self._spi[1])

    def set_heater_duty(self, duty: float) -> None:
        """Slow time-proportioning (window_s). Must be called often (>= 5 Hz)."""
        self._duty = max(0.0, min(1.0, duty))
        phase = ((time.monotonic() - self._t0) % self._window) / self._window
        self._ssr.value = 1 if (self._duty > 0 and phase < self._duty) else 0

    def hw_cutout_tripped(self) -> bool:
        return not self._fuse.value

    def pot_present(self) -> bool:
        return bool(self._pot.value)

    def beep(self, n: int = 1) -> None:
        for _ in range(n):
            self._buzzer.on(); time.sleep(0.1); self._buzzer.off(); time.sleep(0.1)

    def close(self) -> None:
        self._ssr.off()
        self._buzzer.off()
        for d in self._spi:
            d.close()

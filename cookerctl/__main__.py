"""Command line entry point.

  python -m cookerctl list
  python -m cookerctl simulate rice --speed 60
  python -m cookerctl run boil --hardware pi
  python -m cookerctl manual 85 --minutes 20 --hardware sim
"""

from __future__ import annotations

import argparse
import logging
import sys
import time

from .controller import CookerController, State
from .hal import RaspberryPiHardware, SimulatedHardware
from .programs import PROGRAMS


def _line(s) -> str:
    rem = f"{s.stage_remaining_s / 60:5.1f}m" if s.stage_remaining_s is not None else "  -  "
    return (f"[{s.state.value:8}] {s.program or '-':7} {s.stage or '-':7} "
            f"target {s.target_c:5.1f}C pot {s.pot_c:6.1f}C plate {s.plate_c:6.1f}C "
            f"power {s.duty * 100:3.0f}% left {rem}"
            + (f"  FAULT: {s.fault.value}" if s.fault.value != "none" else ""))


def _run(ctrl: CookerController, hw, speed: float, dt: float, report_every: float) -> int:
    simulated = isinstance(hw, SimulatedHardware)
    last_report = -report_every
    t = 0.0
    try:
        while True:
            s = ctrl.step(dt)
            if simulated:
                hw.tick(dt)
            t += dt
            if t - last_report >= report_every:
                print(_line(s), flush=True)
                last_report = t
            if simulated and ctrl.in_final_hold:
                print(_line(s))
                print("simulation finished (reached open-ended hold)")
                return 0
            if s.state in (State.DONE, State.FAULT):
                print(_line(s))
                return 0 if s.state is State.DONE else 2
            time.sleep(dt / speed if simulated else dt)
    except KeyboardInterrupt:
        print("\nstopped by user")
        return 130
    finally:
        ctrl.stop()
        hw.close()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="cookerctl", description="Electric cooker controller")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="list programs")
    for name in ("run", "simulate"):
        p = sub.add_parser(name, help="run a program" + (" in simulation" if name == "simulate" else ""))
        p.add_argument("program", choices=sorted(PROGRAMS))
    m = sub.add_parser("manual", help="hold a fixed temperature")
    m.add_argument("temp", type=float)
    m.add_argument("--minutes", type=float, default=None)
    for p in sub.choices.values():
        if p.prog.endswith("list"):
            continue
        p.add_argument("--hardware", choices=("sim", "pi"), default=None)
        p.add_argument("--speed", type=float, default=60.0, help="sim speed-up factor")
        p.add_argument("--dt", type=float, default=1.0, help="control period (s of sim time)")
        p.add_argument("--report", type=float, default=30.0, help="status interval (s)")
        p.add_argument("-v", "--verbose", action="store_true")

    a = ap.parse_args(argv)
    if a.cmd == "list":
        for p in PROGRAMS.values():
            print(f"{p.name:7} {p.description}")
        return 0

    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    use_pi = a.hardware == "pi" or (a.hardware is None and a.cmd == "run")
    hw = RaspberryPiHardware() if use_pi else SimulatedHardware()
    ctrl = CookerController(hw)
    try:
        if a.cmd == "manual":
            ctrl.start_manual(a.temp, a.minutes)
        else:
            ctrl.start_program(a.program)
    except (RuntimeError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        hw.close()
        return 1
    dt = a.dt if not use_pi else min(a.dt, 0.2)
    return _run(ctrl, hw, a.speed, dt, a.report)


if __name__ == "__main__":
    sys.exit(main())

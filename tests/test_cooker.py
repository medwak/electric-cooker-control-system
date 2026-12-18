import pytest

from cookerctl import CookerController, Fault, State
from cookerctl.hal import SimulatedHardware


def run(ctrl, hw, seconds, dt=1.0):
    for _ in range(int(seconds / dt)):
        ctrl.step(dt)
        hw.tick(dt)
        if ctrl.s.state in (State.DONE, State.FAULT):
            break


def make(**kw):
    hw = SimulatedHardware(**kw)
    return hw, CookerController(hw)


def test_reaches_and_holds_simmer():
    hw, c = make()
    c.start_manual(90)
    run(c, hw, 3600)
    assert c.s.state is State.HOLDING
    assert abs(hw.pot_c - 90) < 2.5


def test_boil_does_not_overshoot_much():
    hw, c = make()
    c.start_manual(100)
    peak = 0
    for _ in range(3600):
        c.step(1.0); hw.tick(1.0)
        peak = max(peak, hw.pot_c)
    assert peak <= 101


def test_program_completes():
    hw, c = make(pot_mass_kg=0.3)
    c.start_manual(60, minutes=2)
    run(c, hw, 4000)
    assert c.s.state is State.DONE
    assert c.s.duty == 0


def test_refuses_start_without_pot():
    hw, c = make(pot_present=False)
    with pytest.raises(RuntimeError):
        c.start_manual(80)


def test_sensor_failure_latches_fault():
    hw, c = make()
    c.start_manual(90)
    run(c, hw, 30)
    hw.inject_sensor_failure()
    run(c, hw, 10)
    assert c.s.state is State.FAULT and c.s.fault is Fault.SENSOR
    assert hw._duty == 0


def test_hw_cutout_faults_and_blocks_reset():
    hw, c = make()
    c.start_manual(90)
    run(c, hw, 10)
    hw.cutout = True
    c.step(1.0)
    assert c.s.fault is Fault.HW_CUTOUT
    with pytest.raises(RuntimeError):
        c.reset_fault()
    hw.cutout = False
    c.reset_fault()
    assert c.s.state is State.IDLE


def test_pot_lift_pauses_then_faults():
    hw, c = make()
    c.start_manual(90)
    run(c, hw, 60)
    hw.remove_pot()
    run(c, hw, 5)
    assert c.s.state is State.HEATING and hw._duty == 0
    hw.place_pot()
    run(c, hw, 5)
    assert hw._duty > 0
    hw.remove_pot()
    run(c, hw, 70)
    assert c.s.fault is Fault.NO_POT


def test_target_limits():
    hw, c = make()
    with pytest.raises(ValueError):
        c.start_manual(250)

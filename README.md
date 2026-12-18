# cookerctl - electric cooker control system

Python control software for an electric hotplate/cooker with PID temperature
control, cooking programs and layered safety. Runs in simulation on any PC and
on a Raspberry Pi with real hardware.

## Run

    python -m cookerctl list
    python -m cookerctl simulate rice --speed 120      # fast simulation
    python -m cookerctl manual 85 --minutes 20 --hardware sim
    python -m cookerctl run boil                        # real hardware (Raspberry Pi)
    python -m pytest -q                                 # tests

## Layout

- `controller.py` - state machine (IDLE/HEATING/HOLDING/DONE/FAULT), PID loop, safety checks
- `hal.py` - `Hardware` interface, `SimulatedHardware`, `RaspberryPiHardware`
- `programs.py` - warm, simmer, boil, rice, stew, fry
- `pid.py` - PID with anti-windup

## Safety layers

1. Independent thermal fuse/cutout in series with the element (hardware, always).
2. Software: plate and pot over-temperature, sensor failure (3 bad reads), no
   temperature response at full power, pot removed > 60 s, max runtime 6 h.
3. Faults latch, turn the heater off and beep; reset refused while the cutout is open.
4. Heater turns off whenever a reading is uncertain or the pot is lifted.

## Raspberry Pi wiring (BCM, edit in `hal.py`)

| Function | Pin |
|---|---|
| SSR control (element) | GPIO18 |
| Buzzer | GPIO23 |
| Thermal fuse monitor | GPIO24 |
| Pot detect | GPIO25 |
| PT100 pot sensor (MAX31865) | SPI0 CE0 |
| PT100 plate sensor (MAX31865) | SPI0 CE1 |

Install on the Pi: `pip install gpiozero spidev`.

Mains wiring must use a proper zero-cross SSR with heatsink, fuse and a
mechanical thermal cutout; have it checked by a qualified electrician.

# xv21

Python library and command-line tool for driving a **Neato XV-series** robot
vacuum (XV-11, XV-21, XV Signature, ...) over its USB serial port: sensors,
LIDAR, and wheels, with the safety rules built in.

> Unofficial. Not affiliated with or endorsed by Neato Robotics.

Most of the value is in [docs/PROTOCOL.md](docs/PROTOCOL.md): what this robot
actually does, measured on hardware. The short version:

- `SetMotor` **replaces** the move in progress; it does not queue.
- A 0-distance `SetMotor` is rejected. The only real stop is disabling and
  re-enabling the wheels.
- Every reply ends with Ctrl-Z. Read to it and a command takes 20 ms, not 600.
- The LIDAR replays a stale scan after spin-up. Don't trust the first 5 seconds.

<p align="center">
  <img src="docs/images/lidar-scan.png" width="480" alt="One 360-degree LIDAR scan drawn as a radar: green dots are returns, faint rays are directions that returned nothing">
</p>

One revolution of the turret: green dots are returns, the faint rays are
directions that returned nothing. Most of a normal room is silence, and
silence is not free space.

## Safety first

**In TestMode the robot does not protect itself.** No drop sensors, no
bumper reflex. This library will not send anything that can move the wheels
unless you open the robot with `floor_confirmed=True` (CLI: `--on-floor`),
which is your statement that a person has checked it is on the floor with
nothing to fall off. Leaving a `test_mode()` block always stops the wheels,
stops the turret and leaves TestMode, even after an error.

Do not flash firmware. See PROTOCOL.md on the bootloader before deciding a
robot is bricked.

## Seeing what the LIDAR misses

The LIDAR is a single slice about 10 cm off the floor, so low things slip
under it. The optional camera check (`xv21.vision`) learns the colours of
your floors and flags anything in the robot's path that doesn't match:

<p align="center">
  <img src="docs/images/camera-stop.jpg" width="560" alt="Camera frame with red boxes over stand legs and a floor cable that the LIDAR beam passed over">
</p>

Red boxes are non-floor patches in the robot's corridor. Here they caught
the legs of a stand and a cable on the floor, 285 mm from the bumper; the
LIDAR saw neither.

## Install

```
pip install .            # core: pyserial
pip install .[vision]    # + numpy, Pillow for the camera floor check
```

On Linux the core also works with no dependencies at all (it falls back to
`termios`), which is handy on a Raspberry Pi.

## Command line

```
xv21 ports                  # find the robot
xv21 charger                # battery, charging state
xv21 sensors                # bumpers, wheel drops, dustbin, DC jack
xv21 scan                   # spin the LIDAR, print nearest object per sector (nothing moves)
xv21 move 300 --on-floor    # 300 mm forward, refused if the LIDAR sees something in the path
xv21 turn -90 --on-floor    # quarter turn left, refused if a corner would clip something
```

## Library

```python
from xv21 import Robot, path_block

with Robot.open(floor_confirmed=True) as r:       # only after checking the floor!
    print(r.battery_volts(), r.tripped())
    with r.test_mode():                            # always restored on exit
        r.lidar_start()
        scan = r.wait_lidar_ready()
        if scan and not path_block(scan.valid, 400):
            hit = r.guarded_move(400, 400, speed=150)   # halts on bumper contact
```

Continuous driving: call `r.drive(d, d, speed)` several times a second with
`d` capped by the free space ahead. Each call replaces the last, so the robot
rolls smoothly and never travels past what the newest scan saw. See
`examples/cruise.py`.

## Tests

```
pip install .[test]
pytest
```

The tests run against a fake robot; no hardware needed.

## Status

Early. Tested on one XV-21 (firmware 3.4) from Linux and Windows. Body
dimensions and turn calibration are from that robot; measure your own.
Not done yet: stall checks during turns, overhang detection, mapping.

## License

MIT. See [LICENSE](LICENSE).

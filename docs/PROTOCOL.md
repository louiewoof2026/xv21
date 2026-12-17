# The XV serial protocol, as measured

What we found driving a Neato XV-21 (firmware 3.4) from a Raspberry Pi and
a Windows laptop. **MEASURED** means we ran it on hardware and checked the
result; **DOCUMENTED** means the robot's own `Help` says so but we have not
exercised it. Most of the surprises are in the "Driving" section.

## Connecting (MEASURED)

- USB CDC serial. Windows binds its own `usbser` driver; Linux shows
  `/dev/ttyACM*`. Nothing to install.
- 115200 baud, 8N1. Set DTR and RTS.
- Send a command terminated by `\n`. The robot echoes the command, then
  replies in CSV (header row first).
- **Every reply ends with Ctrl-Z (`0x1A`).** Read up to it. Waiting for the
  line to go quiet instead costs ~0.6 s per command; reading to Ctrl-Z takes
  ~20 ms. That difference decides whether you can watch the bumpers while
  driving.
- Flush the input buffer before each command, so a late reply to the
  previous command is not read as this one's.
- **One program on the port at a time.** Two readers steal each other's
  replies. Use a lock file.

## Two USB personalities (MEASURED)

| Mode | USB ID | What you see |
|---|---|---|
| Application firmware (normal) | `2108:780B` | a serial port |
| DFU bootloader (stuck) | `0471:DF55` | unknown device, no serial port |

A robot with lights on, no beeps, no buttons, and no serial port is probably
sitting in its bootloader, not dead. Ours came back after a full power
cycle (battery out, hold the button 20-30 s, battery in). **Do not flash
firmware to "fix" it**; images are scarce and the company is gone.

## The robot sleeps (MEASURED)

After about a minute idle the robot sleeps and its USB device disappears.
Pressing Start wakes it. Long-running programs must expect the port to
vanish and come back. Separately, the USB link has dropped mid-drive and
re-enumerated under a new name (`ttyACM0` -> `ttyACM1`) without the board
resetting (odometers kept their totals). Reopen whatever port appears, then
finish your cleanup (stop wheels, turret off, TestMode off).

## Read-only commands (MEASURED, safe any time)

`GetVersion`, `GetCharger`, `GetAnalogSensors`, `GetDigitalSensors`,
`GetButtons`, `GetMotors`, `GetErr`, `GetTime`, `Help`.

### GetCharger
- `FuelPercent` is a guess while `ConfidentOnFuel` is 0. The gauge learns a
  new pack only over a full charge and discharge. `VBattV` is the honest
  number (12-cell NiMH, 14.4 V nominal, ~16.5-17.5 V on the charger).
- `ExtPwrPresent` / `VExtV` show whether a charger is actually delivering.
- There is no serial "new battery" command. `SetFuelGauge` only overwrites
  the shown percentage.

### GetDigitalSensors
Bumpers `LSIDEBIT LFRONTBIT RSIDEBIT RFRONTBIT`, wheel drops
`SNSR_LEFT_WHEEL_EXTENDED SNSR_RIGHT_WHEEL_EXTENDED`, dustbin, and
`SNSR_DC_JACK_CONNECT`. That last one is a switch inside the side power
jack: if it reads 1 with nothing plugged in, the robot refuses to clean
with error 219 ("Please unplug my Power Cable"). Check the jack's wiring
after any disassembly.

### GetMotors
Wheel positions (mm), RPM and `Load%`. **Sample during a move**: once a
move ends, load and RPM read 0. On a thick rug normal straight driving reads
80-100 % load, so load alone is not a stall signal.

## TestMode (MEASURED)

`TestMode On` hands control to you **and turns off the robot's own
protection**: no bumper or drop reflexes. Nothing moves unless commanded,
but anything commanded moves. `SetLDSRotation`, `SetMotor`, `SetLED`,
`SetLCD` and `SetSystemMode` only work in TestMode. Leaving TestMode
appeared to reset the wheel position counters to 0.

## LIDAR (MEASURED)

`SetLDSRotation On`, then `GetLDSScan`: 360 rows
`AngleInDegrees,DistInMM,Intensity,ErrorCodeHEX` then `ROTATION_SPEED,<Hz>`
(~5 Hz). Angle 0 is the front; angles run counter-clockwise from above.

- **Warm-up:** for ~4.5 s after spin-up, rows come back with error codes
  `8050`/`8080`.
- **Stale replay:** the turret also returns its *last scan from before it
  was switched off*, so an early scan can look perfect and be old. Ignore
  everything for the first 5 s, then require two clean scans in a row.
- `8035` with distance 0 = no return. Never plot it as a hit at 0 mm.
- Cap range at ~5000 mm. We saw ~17 m readings at random angles in a 4 m
  room (reflections).
- Error code 0 does not mean trustworthy; weigh by intensity.
- **Silence is not free space.** Half the directions in a normal room return
  nothing (dark, angled or shiny surfaces). A person 1 m away was invisible.
- The beam is one slice ~10 cm up. It misses low things (toys, cables,
  chair-base legs) and overhangs (table edges, chair seats).
- An empty scan usually means the turret's drive belt has failed, a cheap fix.

## Driving (MEASURED): the surprises

`SetMotor LWheelDist <mm> RWheelDist <mm> Speed <mm/s>`. Positive is
forward. Speed is close to real mm/s (300 ≈ 300 mm/s).

1. **A new `SetMotor` REPLACES the move in progress; it does not queue.**
   The new distance counts from where the wheels are now. Three 200 mm moves
   sent 0.1 s apart travelled 244 mm, not 600. Slow serial reads can make it
   *look* like queuing: if each command takes ~1 s to answer, each move has
   nearly finished before the next arrives.
2. **So drive continuously by re-sending.** Several times a second, send
   "go min(lookahead, free space - stopping buffer)". The move never runs
   out (no stutter between moves) and can never reach past what the latest
   scan showed as clear.
3. **A 0-distance `SetMotor` is rejected** ("No recognizable parameters").
   It stops nothing.
4. **The real stop:** `SetMotor LWheelDisable RWheelDisable`, then
   `SetMotor LWheelEnable RWheelEnable`. The rest of the move is discarded.
5. **Turning:** wheel differential (left minus right) per degree is
   surface-dependent: 4.26 mm/deg on laminate, 5.56 on thick carpet. Measure
   real rotation with the LIDAR (cross-correlate two scans from the same
   spot), not odometry: on pile the wheels scrub and odometry lies.
6. **The body is a D.** Square front, round back. Turning in place, the front
   corners swing past the round back's radius and can clip a table leg the
   footprint was clear of. Simulate the footprint through the turn.
7. **The wheels feel what the sensors miss.** Pinned on a chair base below the
   LIDAR slice with no bumper press, the robot swung ~15 deg/s while commanded
   straight. Commanded straight, a growing left/right difference means one
   side is held; little movement means stalled.

## Other writes (DOCUMENTED, think first)

`Clean` (starts a clean, floor only), `DiagTest` (some modes drive the robot
once Start is pressed), `PlaySound`, `SetTime`, `SetSchedule`,
`SetFuelGauge`, `RestoreDefaults` (wipes settings), `Upload` (**firmware.
Never.**).

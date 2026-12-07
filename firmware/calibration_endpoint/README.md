# Servo endpoint calibration sketch

This is a standalone calibration sketch. It does not use the demo state machine,
path planner, or servo-angle mapping. It lets you find pulse widths manually,
one joint at a time, while keeping every other servo output detached.

## Safety and setup

- Secure the robot and support any arm section that could fall when a servo is
  detached. Keep hands and loose objects away from the linkage.
- Use the servo's separate 4.8–6 V supply and connect supply ground to Teensy
  ground. Do not power the servos from a Teensy pin or its 3.3 V output.
- Start with the servo horn/linkage unloaded if possible. Stop immediately if a
  servo buzzes, strains, heats, reaches a mechanical stop, or moves unexpectedly.
- At startup, this sketch leaves all servo outputs detached. It attaches only
  the explicitly selected joint.

## Build and upload

In VS Code, use **File → Open Folder…** and open `firmware/calibration_endpoint`
(the folder containing `platformio.ini`). PlatformIO targets the Teensy 4.1 and
fetches Paul Stoffregen's Servo library because the standalone project does not
bundle it. Run **PlatformIO: Build** or press **Ctrl+Alt+B** to compile without
hardware. When the Teensy is available, connect it by USB and use **PlatformIO:
Upload** to flash this standalone calibration firmware. This replaces the demo
firmware until the demo is uploaded again. Close any other program using the
serial port.

Open the serial monitor at **115200 baud** and set its line ending to **Newline**
or **Both NL & CR**. The monitor is used only for this calibration sketch.

## Commands

| Command | Action |
| --- | --- |
| `select 1` … `select 4` | Attach only D2, D3, D4, or D5 respectively; begin at 1500 µs |
| `+` / `-` | Move the selected servo by the current step |
| `step 1` … `step 25` | Set the pulse increment in microseconds (default 5 µs) |
| `widen low` / `widen high` | Expand the permitted range by 100 µs on that side |
| `status` | Print selected joint, pin, pulse, current bounds, and step |
| `detach` | Disable the active servo signal |
| `help` | Print commands |

The initial permitted range is **1200–1800 µs**. Each explicit `widen` command
extends one side by 100 µs. Firmware clamps the range to **500–2500 µs**. The
project's pulse endpoints are already confirmed by the user's test sketch: 500
µs for 0° and 2500 µs for 180°. This optional tool is not needed to discover
those endpoints; it remains available for manual one-joint pulse checks. Stop
if the servo strains, buzzes, reaches a mechanical stop, or stops moving freely.

## Optional pulse check

1. Select one joint and confirm it moves to the middle of its travel.
2. Move with the default 5 µs steps while watching the servo. Near an endpoint,
   use `step 1` or `step 2` for finer control.
3. Stop before the servo strains, buzzes, presses against a stop, or stops
   making visible progress. Back away from that point by a small amount.
4. If the endpoint has not been reached at the current permitted bound, widen
   that side once, then continue in small steps and inspect again.
5. Record the pulse width for each usable endpoint and which physical direction
   it produces. Repeat for the opposite endpoint and then the next joint.
6. The confirmed project pulse mapping is 500 µs for 0° and 2500 µs for 180°.
   The remaining firmware calibration is the mounted joint's DH q range and
   direction, plus the physical home pose.

Do not treat a commanded pulse as measured joint feedback: the servo receives a
position command, while the Teensy does not read the actual shaft angle.

# Direct joint-angle serial console

This is a standalone PlatformIO project for manually commanding all four servo
shafts. It does not run the demo state machine, obstacle planner, or viewer
stream. Uploading it replaces the currently installed firmware until another
project is uploaded.

## Angle meaning

Enter four servo shaft angles in degrees, in joint order 1 through 4. The sketch
maps 0° to 500 µs and 180° to 2500 µs, matching the user's tested servo code.
These are raw servo shaft commands, not the robot's DH q coordinates. The
program cannot read the actual shaft angle; `status` reports only the last
command sent.

## Build and upload

In VS Code, open this folder (`firmware/joint_angle_console`) as the PlatformIO
project. Run **PlatformIO: Build** or press **Ctrl+Alt+B**. To use it with the
Teensy, connect by USB and run **PlatformIO: Upload**. The serial monitor runs
at **115200 baud**; set its line ending to **Newline** or **Both NL & CR**.

## Commands

Type a complete line and press Enter:

```text
10, 30, 90, 180
```

That commands joint 1 on D2 to 10°, joint 2 on D3 to 30°, joint 3 on D4 to 90°,
and joint 4 on D5 to 180°. All four values are checked before any servo is
commanded. Values must be in the inclusive range 0–180°.

Other commands:

- `status` prints the last commanded angles and corresponding pulse widths.
- `detach` stops signal pulses to all four servos. It does not remove servo
  power, and detached servos may not hold the robot's weight.
- `help` prints the command summary.

At startup, all servo outputs are detached. The first valid angle tuple attaches
all four servo outputs and commands the requested angles. Later tuples update
all four targets. The servo's internal controller moves toward each target; the
sketch does not measure motion accuracy or automatically ramp the command.

## Safe use

- Secure and support the robot before commanding it. If assembling the horns or
  links, set servo angles before attaching the linkage where practical.
- Use the external 5 V servo supply and tie its ground to Teensy ground. Do not
  power the servos from a Teensy pin.
- Keep hands clear and use an unloaded setup for first movement checks. A large
  change in the tuple can move several joints at once.
- This tool is for manual setup and observation. It does not update
  `firmware/src/ServoConfig.h`, identify DH joint limits, or determine the
  physical home pose automatically. Record those values separately before
  enabling the demo firmware.

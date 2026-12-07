# Standalone servo signal calibration

This is a separate PlatformIO project for checking one servo signal at a time. It does not include or compile the demo state machine or obstacle planner.

## Pin mapping

| Joint | Teensy 4.1 pin |
| --- | --- |
| 1 | D2 |
| 2 | D3 |
| 3 | D4 |
| 4 | D5 |

The demo button on D6 is not used by this program.

## Safety limits

- At startup, no servo is attached and no servo pulse is sent.
- `select 1` through `select 4` attaches only the selected servo and commands 1500 µs.
- `step +10` and `step -10` adjust the pulse by at most 10 µs per command.
- The initial software window is 1450–1550 µs. This narrow window is only for direction checks near the nominal 1500 µs center. The user's test sketch has separately confirmed the endpoints used by the project: 500 µs for 0° and 2500 µs for 180°.
- Use the robot secured with the selected joint free to move. Power the servos from an appropriate external supply and connect its ground to Teensy ground. The Smraza product information lists 4.8–6.0 V operation; see the [manufacturer listing](https://www.smraza.com/products/smraza-10-pcs-sg90-9g-micro-servo-motor-kit-for-rc-robot-arm-helicopter-airplane-car-boat-control-arduino-project-s51).
- Detaching stops the signal; it does not remove servo power. Remove servo power if the joint must stop immediately.

## Use

1. Open `firmware/calibration/` as its own VS Code/PlatformIO project.
2. Build and upload this project, not the demo project.
3. Open the serial monitor at 115200 baud with newline line endings.
4. Enter `select 1` to test joint 1 on D2. Use `step +10` or `step -10` to observe direction. Repeat with joints 2–4 on D3-D5.
5. Use `center` to return the selected servo command to 1500 µs, `status` to inspect the selection, and `detach` to stop servo signal pulses.
6. Record each joint's observed direction and pulse response before setting its `ServoCalibration` values in `firmware/src/ServoConfig.h`.

Do not widen the pulse window until the servo's valid pulse limits and each mounted joint's mechanical limits have been established.

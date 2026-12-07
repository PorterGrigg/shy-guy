# Project workflow

## Project scope

This project uses a Teensy 4.1 to control a four-joint robot with four Smraza SG90 9g micro servos marked S51. Four demo records hold a goal position and object position/radius; the object is the obstacle. A pushbutton advances the demo state. No onboard sensors are in scope. The DH table is in `previous code/exam_robot.py` and transcribed to `firmware/src/robot_model.h`; the physical scale is 40 mm per planner unit. The current pin map is servo signals D2-D5 for joints 1-4 and an active-low pushbutton on D6. The user-confirmed endpoint pulses are 500 µs for 0° and 2500 µs for 180°. Confirm the DH joint-angle ranges, per-joint direction, physical home pose, servo supply, and common ground before enabling motion. Do not guess those values.

## Working conventions

- Keep hardware-independent behavior separate from board-specific input/output code where practical.
- Before translating Python behavior, identify the inputs, outputs, units, timing assumptions, and safety limits in the existing code.
- Record consequential design choices and AI-assisted changes in `AI-ATTRIBUTION.md`. Say what changed and what was actually reviewed or run; do not claim a build, upload, or hardware test unless it happened.
- Keep a concise command history in `AI-ATTRIBUTION.md`: exact command, purpose, result, and whether it was run on the host or on the Teensy.
- Do not guess board identifiers, pins, servo pulse ranges, sensor units, or supply requirements. Confirm these from the selected hardware documentation.
- Make the servo power and signal arrangement explicit in the wiring notes before connecting hardware. Do not assume the Teensy can power the servos.
- Keep demo locations in `firmware/src/DemoScenarios.cpp`, button-driven state transitions in `DemoStateMachine.*`, path planning in `JointPlanner.*`/`planner.h`, and joint-to-pulse calibration/output in `ServoController.*`/`ServoConfig.h`.
- Do not enable servo output until all four pin/pulse/joint calibrations and the physical home pose are confirmed. Demo scenarios without real locations must remain disabled.

## Build and upload workflow

The commands below are PlatformIO examples, not verified project commands. Use them only after installing PlatformIO, selecting the actual Teensy board identifier, adding a valid `platformio.ini`, and confirming the upload method for that board.

```sh
pio project init --board <platformio-board-id>
pio run
pio run --target upload
pio device monitor --baud 115200
```

The usual development loop is:

1. Make a small code change and record its purpose.
2. Build for the selected Teensy board and resolve compiler errors.
3. Upload only with the board connected and the selected upload method configured.
4. Check serial output and test servo motion with the robot secured and clear of obstacles.
5. Record the exact commands and results in `AI-ATTRIBUTION.md`.

When the project adopts a different toolchain, replace these examples with the verified commands and configuration for that toolchain.

# Teensy firmware upload workflow

This document describes the repeatable process for compiling and uploading firmware from a Windows development computer. The project targets a Teensy 4.1 with PlatformIO in VS Code; the firmware project is in `firmware/` and uses board ID `teensy41`. Servo pins and calibration remain unconfigured.

## Project setup record

Fill in these items when the hardware and toolchain are chosen:

| Setting | Project value |
| --- | --- |
| Teensy model and revision | Teensy 4.1 |
| Toolchain | PlatformIO in VS Code (planned) |
| PlatformIO board ID, if used | `teensy41` |
| Firmware project folder | `firmware/` |
| Upload method | PlatformIO Teensy GUI uploader, default; confirm on first upload |
| USB type / serial setting | USB serial (PlatformIO default) |
| Serial monitor baud rate | 115200 |
| Servo model | Four Smraza SG90 9g micro servos marked S51 |
| Servo signal pins | Joint 1 D2; joint 2 D3; joint 3 D4; joint 4 D5 |
| Demo button pin | D6, active-low with `INPUT_PULLUP` |

The canonical pin and confirmed pulse record is [Hardware Pin Map](HARDWARE-PIN-MAP.md).
| Tested firmware version / commit | TBD |

The object position and radius are the planner's obstacle input; the goal position is the end-effector target. Four button-selected demo scenarios (Python cases 0–3) are stored in firmware. There are no onboard sensors in scope. PlatformIO documents Teensy 4.1 with board ID `teensy41`, Arduino framework, and the Teensy upload tools. Smraza lists 4.8–6.0 V operating voltage and 120° maximum angle for the SG90 S51; confirm the exact units and safe mounted range before motion. Do not copy a pin assignment, USB setting, servo pulse limit, or upload option without checking it against the selected hardware.

The demo button is D6 wired to GND when pressed; firmware configures it as `INPUT_PULLUP`, so a press reads LOW. Servo signal pins map joints 1-4 to D2-D5. The servo outputs use the PJRC `Servo` library's timed pulse interface, not `analogWrite` duty-cycle PWM. The user-provided test code confirms `attach(pin, 500, 2500)`, mapping 0° to 500 µs and 180° to 2500 µs. DH joint-angle calibration, per-joint direction, and physical home pose remain unset.

Pulse-endpoint discovery is not required: the user has already tested the 500 µs and 2500 µs endpoints. The separate [servo check project](../firmware/calibration/README.md) can still be used for one-joint-at-a-time direction checks; confirm each mounted joint's DH-coordinate direction and safe mechanical limits before enabling demo playback.

## Manual joint-angle setup firmware

For assembly, home-pose selection, and direct servo checks, open
`firmware/joint_angle_console/` as its own PlatformIO project. Build it, upload
it to the Teensy, then open the serial monitor at 115200 baud with newline
endings. Enter four servo shaft angles in degrees, such as `10, 30, 90, 180`.
The values map across the confirmed 500–2500 µs endpoints and correspond to
joints 1-4 on D2-D5. This console does not use DH q angles and does not measure
actual shaft positions. Upload the demo project again when returning to
button-driven obstacle-avoidance operation.

## First-time computer and project setup

1. Identify the exact Teensy model. Check its supported toolchain and pinout in the manufacturer's documentation.
2. Choose one build path:
   - **PlatformIO in VS Code:** Install the PlatformIO IDE extension, create a Teensy project using the board ID for the selected model, and keep the board and framework settings in `platformio.ini`.
   - **Arduino toolchain:** Install Arduino IDE 2 and add Teensy support through its Boards Manager. VS Code can still be used to edit the sketch, but compile and upload through the configured Arduino/Teensy toolchain.
3. Install only the drivers or supporting software required by the chosen operating system, board, and upload path. Teensy Loader is part of the standard Teensy programming flow and is launched by Arduino's Verify/Upload workflow; PlatformIO's Teensy platform documents its own upload tools and behavior.
4. Create or open the firmware project and verify that it targets the exact board. Record the configuration and toolchain versions in the project notes.
5. Connect the Teensy directly to the computer with a USB data cable. Confirm the board is recognized. Use the board's physical program button if the uploader asks for bootloader mode.
6. Before connecting the robot, build and upload a minimal blink or serial-output program. Confirm that the expected LED or serial output changes after upload.

## PlatformIO upload loop

These commands apply only after PlatformIO is installed and `platformio.ini` contains a verified Teensy board configuration. Run them in the firmware project directory.

```sh
pio run
pio run --target upload
pio device monitor --baud 115200
```

The first command compiles without uploading. Upload only after the build succeeds. The serial monitor baud rate must match the firmware's `Serial.begin(...)` setting; change `115200` if the project chooses another rate. If more than one board is connected, configure or specify the intended upload port using the syntax supported by the selected PlatformIO platform.

## Arduino IDE with Teensy support upload loop

1. Open the sketch in Arduino IDE, or edit it in VS Code and open the same sketch in Arduino IDE.
2. Select the exact Teensy model in the board menu. Select the appropriate USB type and other board options for the project.
3. Use **Verify** to compile. Fix all errors before uploading.
4. Use **Upload**. Teensy Loader handles programming; follow its prompt and press the Teensy program button if needed.
5. Confirm that the loader reports successful programming and that the sketch starts after upload.
6. If the sketch uses serial output, select the Teensy's serial port and open Serial Monitor at the baud rate configured in the sketch.

Menu labels and available options depend on the installed Arduino and Teensy support versions. Use the current PJRC instructions if the UI differs.

## Robot-connected upload and bring-up

1. Secure the robot so joints cannot strike a person, fixture, or nearby equipment. Keep the arm clear of obstacles and remove tools or loose items from its motion area.
2. Confirm the servo supply, wiring, signal pins, and common-ground arrangement against the servo and Teensy documentation. Do not power servos from a Teensy pin or assume the board's USB supply can power them.
3. For the first firmware upload, keep servo power disconnected or use the project's approved safe state. Confirm that startup does not command a sudden full-range movement.
4. Build, upload, and verify one change at a time. Begin with serial diagnostics and bounded, low-risk movement of one joint; then add the remaining joints.
5. Record the exact command or UI action, board/toolchain configuration, result, and any error in `AI-ATTRIBUTION.md`.

## Troubleshooting checklist

- **No board detected:** Check the USB cable supports data, reconnect directly, inspect the selected board and port, and use the program button if the loader requests it.
- **Compile fails:** Confirm the selected board, framework, library versions, source file location, and `platformio.ini` or Arduino board options. Keep the complete compiler error in the log when it affects the project.
- **Upload waits for the board:** Start the upload again and press the physical program button when prompted. Check the official Teensy Loader instructions for the selected board and operating system.
- **Upload succeeds but no serial output appears:** Confirm the sketch selects the intended USB serial mode, use the correct serial port, and set the monitor baud to match `Serial.begin(...)`.
- **Servos twitch, stall, or reset the board:** Stop the test and disconnect servo power. Recheck the separate servo supply, shared ground, wiring, and current capacity before continuing.
- **Unexpected movement:** Stop the test, disconnect servo power, and verify startup state, calibrated pulse limits, joint direction, and coordinate mapping before another motion test.

## Upload record template

Add a record to `AI-ATTRIBUTION.md` for each meaningful build/upload checkpoint:

```text
Date:
Board / toolchain configuration:
Source revision:
Build command and result:
Upload action and result:
Serial / motion check:
Issues and next action:
```

## References

- [PJRC Teensy software setup tutorial](https://www.pjrc.com/teensy/tutorial.html)
- [PJRC Teensyduino installation and board support](https://www.pjrc.com/teensy/td_download.html)
- [PJRC Teensy Loader](https://www.pjrc.com/teensy/loader.html)
- [PlatformIO Teensy platform documentation](https://docs.platformio.org/en/stable/platforms/teensy.html)
- [PJRC Servo library for Teensy](https://www.pjrc.com/teensy/td_libs_Servo.html)
- [PJRC Servo library for Teensy](https://www.pjrc.com/teensy/td_libs_Servo.html)

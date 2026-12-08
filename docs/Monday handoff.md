# Monday project handoff

**Last updated:** Monday, December 7, 2026  
**Resume with:** [Monday verification checklist](Monday%20verification%20checklist.md)

## Current confirmed setup

- Board: Teensy 4.1.
- Servo signal pins: joint 1 D2, joint 2 D3, joint 3 D4, joint 4 D5.
- Demo button: D6 connected to GND; firmware uses `INPUT_PULLUP`, so a press reads LOW.
- Servo pulse endpoints, confirmed using the user's test sketch: 500 µs commands 0° and 2500 µs commands 180°.
- Servo power: separate 5 V supply with its ground tied to Teensy ground.
- No sensors are in scope. Demo scenarios supply the goal, obstacle position, and radius.
- Later demo motions start from the previous path's last commanded joint pose.

The current pin and pulse record is [Hardware Pin Map](HARDWARE-PIN-MAP.md).

## Firmware and build status

- The separate `firmware/joint_angle_console/` PlatformIO project now builds successfully for Teensy 4.1. It has not been uploaded or tested on hardware yet.

- The main demo firmware was rebuilt successfully for Teensy 4.1 with the temporary bench override, protocol-v2 attempt telemetry, and 4 mm goal tolerance on 2026-12-07. The latest build has not yet been uploaded or evaluated on the servos.
- `firmware/src/DemoStateMachine.h` now assigns the button to D6.
- `firmware/src/ServoConfig.h` maps joints to D2-D5 and contains the confirmed 500/2500 µs endpoints. It currently has an explicit **temporary unassembled-servo bench override**: each bench q range is -90°..+90° (radians in code), direction is forward, the bench mapping entries are enabled, and the target q is zero. `kHomePoseConfirmed` remains false; `kBenchServoTestMode` is what temporarily permits startup. The firmware prints a bench-only warning. This profile is not calibrated for the assembled robot. Set `kBenchServoTestMode` false and replace the bench mappings with measured limits/directions/home pose before attaching links or running the robot demo.
- `firmware/calibration/` direction-check project now builds successfully for Teensy 4.1 and generates `.pio/build/teensy41/firmware.hex`. This was a build only; it has not been uploaded or checked on hardware.
- The separate optional `firmware/calibration_endpoint/` project previously failed because PlatformIO could not find `Servo.h`. The Servo dependency was added afterward, but that optional project has not been rebuilt.
- The user installed the viewer dependencies into `firmware/host_viewer/.venv` and confirmed that offline replay opens and renders the sample path. `PyOpenGL` was added to `requirements.txt` after the initial missing-`OpenGL` import error.
- The viewer already supports live `--port COMx` input. Firmware protocol v2 includes planner status and sends up to 400 sampled joint states for both converged plans and failed attempts; failed attempts display red and are not executed by servos. The planner checks the three nonzero modeled DH segments against the obstacle and begins nonadjacent-link repulsion at 48 mm with a 40 mm hard boundary. The latest Teensy build succeeded on 2026-12-07 but still needs upload and physical inspection. A `--mock-live examples/sample_path.csv --repeat` mode remains available for PC-only viewer input.
- Nothing has been uploaded to or tested on the Teensy/robot in this work session.

## Calibration status

Pulse endpoint discovery is complete for the project; do not spend the Monday session searching for the 0° and 180° pulse widths again.

Use `firmware/joint_angle_console/` to command an angle tuple such as
`10, 30, 90, 180`. The values are raw servo shaft angles, not DH q coordinates.
The console starts with servo outputs detached; the first valid tuple attaches
all four signals and commands the angles. `status` reports commanded targets,
not measured positions. Keep the robot secured, since all four joints receive
each tuple and a large change can move several joints at once.

The remaining servo setup is to determine, for each mounted joint:

1. Its safe minimum and maximum DH q values in radians.
2. Whether increasing DH q maps toward the servo's 0° or 180° direction.
3. A physical home pose and its matching four-angle `kHomePose` values.

`firmware/calibration/` is the narrow-window direction-check sketch (1450–1550 µs). The newer `firmware/calibration_endpoint/` project is optional for manual one-joint pulse checks; endpoint finding is not required. See the respective README files before using either sketch.

## First steps on Monday

## Next step without the hardware

Rebuild the main demo project by opening `firmware/` in VS Code/PlatformIO and
running **Build**. Its previous successful build predates the current D2-D5
servo mapping, D6 button assignment, and 500/2500 µs pulse configuration. This
is a compile-only step; do not choose Upload. The direct-angle console has
already built successfully.

The next desktop-only task after the main build is to install
`firmware/host_viewer/requirements.txt` and run the viewer with
`--replay examples/sample_path.csv --repeat` from the host viewer directory.

## First steps with the hardware

1. Connect the Teensy by USB and upload the already-built angle-console firmware. Confirm no servo signal is emitted until a valid four-angle tuple is entered.
2. Check the wiring against [Hardware Pin Map](HARDWARE-PIN-MAP.md). Secure/support the robot, use the external servo supply, and tie supply ground to Teensy ground.
3. Use the angle console to position the unloaded servos/linkages and find a suitable home pose. Check each mounted joint's direction and safe DH q limits. Enter those values and the confirmed pulse endpoints in `firmware/src/ServoConfig.h`; set `calibrated` true only for mappings that have been checked.
4. Record the physical home pose, then set `kHomePose` and `kHomePoseConfirmed` only when the values match the arm.
5. Rebuild the demo firmware if configuration values changed, then upload it with servo power disconnected. Follow the remaining viewer and motion checks in the Monday verification checklist.

## Files to pick up with

- [Monday verification checklist](Monday%20verification%20checklist.md)
- [Hardware pin map](HARDWARE-PIN-MAP.md)
- [Servo configuration](../firmware/src/ServoConfig.h)
- [Direct joint-angle console](../firmware/joint_angle_console/README.md)
- [Calibration direction-check guide](../firmware/calibration/README.md)
- [Optional pulse-check guide](../firmware/calibration_endpoint/README.md)
- [Upload workflow](UPLOAD-WORKFLOW.md)
- [Conversion stages](PYTHON-TO-TEENSY-STAGES.md)


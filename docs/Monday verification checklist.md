# Monday verification checklist

For the project status and exact starting point, see [Monday handoff](Monday%20handoff.md).

## Confirmed servo pulse endpoints

The user-provided test sketch has already confirmed 500 µs maps to 0° and 2500 µs maps to 180°. Do not spend Monday searching for these pulse endpoints. The remaining motion setup is confirming each mounted joint's DH-coordinate range and direction, plus the physical home pose. The standalone endpoint tool is optional if you want to recheck pulse behavior; its procedure is in `firmware/calibration_endpoint/README.md`.

Use this checklist in order when the Teensy and robot are available. Keep the demo firmware's servo output disabled until the DH joint-angle ranges, per-joint direction, and physical home pose are confirmed. The pulse endpoints are already known: 500 µs for 0° and 2500 µs for 180°.

No new pulse-endpoint search mode is needed for Monday: the tested pulse mapping is already known. The remaining software configuration is per-joint DH-coordinate limits, direction, and physical home pose. The optional direction-check sketch has a narrow range and is not the source of the 0°/180° endpoint values.

## Before powering the servos

1. **Connect the Teensy by USB and identify its port.** Confirm the Teensy 4.1 is recognized and note its COM port. Keep the external servo supply disconnected.
2. **Upload the direct-angle console.** It has already built successfully. Open `firmware/joint_angle_console/` in VS Code/PlatformIO and upload it. Open the serial monitor at 115200 baud with newline line endings. Confirm that boot sends no servo pulses. This console accepts four servo shaft angles in degrees per line.
3. **Secure and inspect the arm.** Fix the base in place, clear the workspace, and make sure each joint can move without striking people, fixtures, or loose items.
4. **Check servo wiring and power.** Confirm joint signals D2-D5 for joints 1-4, button D6, an external 4.8–6 V servo supply, and a shared ground between the supply and Teensy. Do not power the servos from a Teensy pin.

## Set and check servo angles

5. **Command a safe starting tuple.** With the arm secured and the linkages unloaded where practical, type four angles such as `90, 90, 90, 90` and press Enter. Use 90° only if it is safe for the current mechanical setup; the console commands all four joints together. It sends no pulses until it receives a valid tuple.
6. **Check each joint's direction and setup angle.** To move one joint, change only its value in the next four-angle tuple and keep the other three at their last commanded angles. Record the observed movement relative to the DH q direction and watch for noise, heating, or binding. Use `status` to see the last commanded angles; it does not measure actual shaft positions. Follow the direct-angle console README for commands and pin order.
7. **Use the confirmed pulse endpoints in the servo configuration.** `firmware/src/ServoConfig.h` now records 500 µs for servo angle 0° and 2500 µs for 180° on each joint.
8. **Set each mounted joint's DH-coordinate range and direction.** Record the minimum and maximum DH q values in radians and whether increasing q moves toward the 0° or 180° servo endpoint. The firmware maps the configured q range linearly across 500–2500 µs, reversed when configured. A servo shaft angle of 0° or 180° does not by itself determine the robot's DH q value, and the robot's safe usable range may be narrower than the servo's full travel.
9. **Enter the measured values in `firmware/src/ServoConfig.h`.** For each joint, set pin, `minJointRadians`, `maxJointRadians`, `minPulseMicroseconds`, `maxPulseMicroseconds`, and `reversed`. Set `calibrated` true only after that joint's mapping has been checked.

## Confirm home and preview a path

10. **Choose and verify a safe home pose.** Record the four DH q values in radians in `kHomePose`. Check that each value is inside its calibrated joint range and that the physical arm can safely reach it. Set `kHomePoseConfirmed` true only after the physical pose and software values agree.
11. **Build and upload the demo firmware with servo power disconnected.** Use the main project in `firmware/`, not the calibration project. Check that the startup messages are sensible and that the button is D6.
12. **Start the PC path viewer on the Teensy's COM port.** Install `firmware/host_viewer/requirements.txt`, close PlatformIO/Arduino Serial Monitor, and run `path_viewer.py --port COMx`. The viewer needs exclusive access to the serial port.
13. **Press D6 once and inspect Test 0 in the viewer.** Confirm that the goal, obstacle sphere, arm pose, and path appear. Check that the path stays within the configured joint ranges and maintains the configured 40 mm centerline clearance for nonadjacent links. If the planner reports non-convergence or unresolved self-collision, do not enable servo power for that path.

## Enable and verify physical motion

14. **Prepare for the startup move.** With servo power disconnected, place the arm near the calibrated midpoint pose and ensure the robot remains secured and clear. Then connect the external servo supply and reset the Teensy so the center-to-home startup sequence runs with the arm visible.
15. **Observe the startup center-to-home move.** Be ready to remove servo power if a joint moves unexpectedly, binds, or approaches a mechanical stop. Do not continue until all four joints move as expected.
16. **Run one demo state at a time.** Press D6 for Test 0, inspect the viewer and physical motion, then continue through Tests 1-3 only after the prior path completed safely. Each subsequent plan starts from the previous path's last commanded pose.
17. **Record results in `docs/AI-ATTRIBUTION.md`.** Note the board/COM port, firmware revision, pulse endpoints, DH q limits, home pose, viewer output, serial status, and any physical issues. Record which checks were completed and leave any failed or skipped step open.

## Stop conditions

- Stop and disconnect servo power for unexpected movement, sustained buzzing, binding, a reset, or a wiring/power concern.
- Do not set `calibrated` or `kHomePoseConfirmed` true to bypass missing measurements.
- Treat a partial or missing viewer path record as a serial/viewer issue; it is not evidence that the planner produced a safe path.

# Monday verification checklist

Use this checklist in order when the Teensy and robot are available. Keep the demo firmware's servo output disabled until the joint-to-pulse calibration and home pose are confirmed. The calibration sketch currently supports direction checks only in a narrow 1450–1550 µs window; it cannot yet find the full 0° and 180° pulse endpoints.

Before the hardware session, prepare a bounded incremental endpoint-calibration mode. If that update is not ready, stop after the narrow-window direction checks and do not attempt full-travel calibration.

## Before powering the servos

1. **Connect the Teensy by USB and identify its port.** Confirm the Teensy 4.1 is recognized and note its COM port. Keep the external servo supply disconnected.
2. **Upload the standalone calibration project.** Open `firmware/calibration/` in VS Code/PlatformIO, build, and upload it. Open the serial monitor at 115200 baud with newline line endings. Confirm that boot sends no servo pulses.
3. **Secure and inspect the arm.** Fix the base in place, clear the workspace, and make sure each joint can move without striking people, fixtures, or loose items.
4. **Check servo wiring and power.** Confirm joint signals D3-D6, button D2, an external 4.8–6 V servo supply, and a shared ground between the supply and Teensy. Do not power the servos from a Teensy pin.

## Calibrate one joint at a time

5. **Connect only joint 1 to D3 and apply servo power.** In the calibration monitor enter `select 1`, check `status`, then use `step +10` or `step -10` to confirm direction near 1500 µs. Keep each command within the sketch's 1450–1550 µs window. Use `center` or `detach` when finished.
6. **Repeat the direction check for joints 2-4.** Select joints 2, 3, and 4 on D4-D6, one at a time. Record the observed direction and any unusual noise, heating, or binding.
7. **Prepare full-travel endpoint calibration before searching for 0°/180°.** The current calibration sketch cannot leave 1450–1550 µs. Do not widen that range blindly or command a known servo endpoint. Use an updated, bounded incremental calibration sketch and stop before a mechanical stop or sustained servo strain.
8. **Measure each mounted joint's robot-coordinate limits and pulse endpoints.** Record the pulse width corresponding to each chosen minimum and maximum DH joint angle. Record the DH q limits in radians; a servo shaft angle of 0° or 180° does not by itself determine the robot's q values. Note whether the pulse-to-q direction is reversed.
9. **Enter the measured values in `firmware/src/ServoConfig.h`.** For each joint, set pin, `minJointRadians`, `maxJointRadians`, `minPulseMicroseconds`, `maxPulseMicroseconds`, and `reversed`. Set `calibrated` true only after that joint's mapping has been checked.

## Confirm home and preview a path

10. **Choose and verify a safe home pose.** Record the four DH q values in radians in `kHomePose`. Check that each value is inside its calibrated joint range and that the physical arm can safely reach it. Set `kHomePoseConfirmed` true only after the physical pose and software values agree.
11. **Build and upload the demo firmware with servo power disconnected.** Use the main project in `firmware/`, not the calibration project. Check that the startup messages are sensible and that the button is D2.
12. **Start the PC path viewer on the Teensy's COM port.** Install `firmware/host_viewer/requirements.txt`, close PlatformIO/Arduino Serial Monitor, and run `path_viewer.py --port COMx`. The viewer needs exclusive access to the serial port.
13. **Press D2 once and inspect Test 0 in the viewer.** Confirm that the goal, obstacle sphere, arm pose, and path appear. Check that the path stays within the configured joint ranges and maintains the configured 40 mm centerline clearance for nonadjacent links. If the planner reports non-convergence or unresolved self-collision, do not enable servo power for that path.

## Enable and verify physical motion

14. **Prepare for the startup move.** With servo power disconnected, place the arm near the calibrated midpoint pose and ensure the robot remains secured and clear. Then connect the external servo supply and reset the Teensy so the center-to-home startup sequence runs with the arm visible.
15. **Observe the startup center-to-home move.** Be ready to remove servo power if a joint moves unexpectedly, binds, or approaches a mechanical stop. Do not continue until all four joints move as expected.
16. **Run one demo state at a time.** Press D2 for Test 0, inspect the viewer and physical motion, then continue through Tests 1-3 only after the prior path completed safely. Each subsequent plan starts from the previous path's last commanded pose.
17. **Record results in `docs/AI-ATTRIBUTION.md`.** Note the board/COM port, firmware revision, pulse endpoints, DH q limits, home pose, viewer output, serial status, and any physical issues. Record which checks were completed and leave any failed or skipped step open.

## Stop conditions

- Stop and disconnect servo power for unexpected movement, sustained buzzing, binding, a reset, or a wiring/power concern.
- Do not set `calibrated` or `kHomePoseConfirmed` true to bypass missing measurements.
- Treat a partial or missing viewer path record as a serial/viewer issue; it is not evidence that the planner produced a safe path.

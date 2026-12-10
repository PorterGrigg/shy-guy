# Python-to-Teensy transformation stages

This plan tracks the conversion of the robot's Python path planner into Teensy 4.1 firmware for four servo-driven joints. The current demo uses four goal, obstacle-center, and obstacle-radius records compiled into the firmware; changing locations requires editing the scenario table and uploading updated firmware. There are no onboard sensors or live coordinate input. A stage is complete only when its exit criteria are met and its outcome is recorded in `AI-ATTRIBUTION.md`.

The confirmed hardware is a Teensy 4.1 and four Smraza SG90 9g micro servos marked S51. The project uses PlatformIO (`teensy41`, Arduino framework). The arm DH table is present in `previous code/exam_robot.py`; one planner unit is 40 mm, per the user's clarification, despite the Python comment that says meters. Four demo records are stored in firmware and advanced by a button. The button is D6, servo signals are D2-D5, and the tested shaft pulse mapping is 500 µs at 0° and 2500 µs at 180°. The user reports calibration complete: the q=0 home pose, per-joint ranges, and direction mappings are recorded in `RobotConfig.h` and `ServoConfig.h`. Servos use an external 5 V supply and share ground with the Teensy. The user confirms the latest firmware revision succeeded and all four latest scenarios passed; the report does not specify whether physical robot motion was part of that validation.

### Source review so far

- For a file-by-file Python-to-firmware crosswalk and runtime walkthrough, see [`PYTHON-TO-TEENSY-FILE-MAP.md`](PYTHON-TO-TEENSY-FILE-MAP.md).
- `previous code/submission.py` defines `compute_robot_path(q_init, goal, obst_location, obst_radius)` and returns a sequence of joint configurations. Its sample values are hard-coded for visualization; it has no serial input or servo output.
- The planner iteratively reduces end-effector position error with a damped Jacobian update and adds repulsion near the supplied obstacle. It limits each joint update to `pi/200` radians and defaults to 5001 iterations in `compute_robot_path`.
- `previous code/exam_robot.py` defines four revolute joints with DH rows `[pi/2, 4, 0, pi/2]`, `[pi/6, 0, 0, pi/2]`, `[0, 4, 0, pi/2]`, and `[pi/6, 0, 2, pi/2]`. Per the user, one planner length unit is 40 mm. The source comment's meter label is inconsistent. The DH file does not define joint limits; the calibrated q-coordinate ranges are configured in `ServoConfig.h`.
- `previous code/kinematics.py` contains the DH forward-kinematics and geometric-Jacobian formulas. `dynamics.py` is not called by the submitted planner.
- The obstacle-link Jacobians in `submission.py` construct temporary arms using hard-coded dimensions; this assumption remains a known difference from the supplied DH model.
- `firmware/src/planner.h` ports the submitted attraction update, obstacle repulsion samples, capped joint step, and bounded path storage. It retains temporary obstacle Jacobians and the source's small aligned-x/y escape step. It also applies soft joint-limit repulsion in the task Jacobian's damped null space, clamps each update to configured q bounds, and repels nonadjacent link centerlines using their closest points and relative Jacobians. It does not directly command servos or parse coordinates.
- `previous code/visualization.py` provides the Python `VizScene` viewer. It depends on desktop packages including PySide6, PyQtGraph OpenGL, Matplotlib, and NumPy. The PC-side viewer is implemented in `firmware/host_viewer/path_viewer.py`; it displays versioned path records sent from firmware. It is not code that runs on the Teensy.
- Demo code is separated into `DemoScenarios.*` (locations), `DemoStateMachine.*` (button-driven selection), `JointPlanner.*` (scenario to joint path), and `ServoController.*` plus `ServoConfig.h` (calibrated joint-angle to servo-pulse mapping). `main.cpp` coordinates these modules.
- Demo states 0-3 now use the four requested Python cases converted to millimeters. Their start configurations in the Python tests are all `[0, 0, 0, 0]`.
- During the button-driven sequence, startup commands the calibrated joint midpoints and then steps toward the configured home pose before button polling begins. `main.cpp` stores the last commanded joint angles for subsequent plans. The user confirmed that each demo should begin from the previous demo's finish position. The servos close their position loop internally, but the standard command interface does not return measured joint angles to the Teensy.
- The button uses Teensy pin D6 with `INPUT_PULLUP` and active-low press detection. Servo signal pins D2-D5 map to joints 1-4. Servo output uses the Teensy `Servo` library's pulse-width interface. User-reported DH angle ranges, direction, and home pose are configured; a fresh build and physical verification remain outstanding.

## Stage 0 — Confirm hardware and development setup

**Work:** Confirm the Teensy 4.1 and four S51 servos. Four demo records now supply object position/radius and goal position, selected by the button state machine. Use one planner length unit as 40 mm. The user-provided test confirms pulse endpoints of 500 µs for 0° and 2500 µs for 180°. Confirm the physical home pose, DH joint limits and directions, servo supply, common ground, and toolchain setup; button and servo signal assignments are D6 and D2-D5.

**Exit criteria:** Hardware inventory and wiring outline exist; DH model, 40 mm length scale, input/home-pose approach, wiring, and servo limits are recorded; board, framework, and upload method are configured; a basic blink or serial test builds and uploads successfully.

## Stage 1 — Capture Python behavior and requirements

**Work:** Inventory the current Python files and libraries. Describe the planner inputs (`q_init`, goal xyz, obstacle xyz, obstacle radius), joint-path output, coordinate conventions, units, timing, and known limits. Compare the hard-coded obstacle-link geometry with the supplied arm model.

**Exit criteria:** The existing behavior and exact arm model are documented well enough to compare against the port. Assumptions and missing input, servo, or motion details are listed explicitly.

## Stage 2 — Define the firmware architecture and interfaces

**Work:** Keep demo locations, button state transitions, joint planning, calibrated servo pulse conversion, and orchestration in separate modules. Define how invalid coordinates, unreachable goals, and planner non-convergence are reported.

**Exit criteria:** Module boundaries, units, timing expectations, and safe-state behavior are documented before hardware-specific behavior is embedded in the control logic.

## Stage 3 — Port and compare hardware-independent logic

**Work:** Translate the Python calculations and decision logic into C++ in small pieces. Preserve the documented units, limits, and edge-case behavior. Generic DH forward-kinematics and position-Jacobian routines are in `firmware/src/kinematics.h`, the supplied table is in `firmware/src/robot_model.h`, and the planner update is in `firmware/src/planner.h`. Compare the planner against Python reference cases before enabling movement.

**Exit criteria:** Each translated behavior has a recorded comparison against its Python reference cases, and differences are explained or corrected. The latest C++ source has a clean build, and numerical differences from Python are recorded.

## Stage 4 — Configure and avoid DH joint limits

**Work:** Configure each joint's minimum and maximum q values in radians in `ServoConfig.h`, using the robot's DH coordinates. Calibrate the pulse-width mapping to those same q endpoints for each mounted servo. Pass the configured limits into the planner, add a soft repulsion term near the limits, project that bias into the damped task Jacobian's null space, and hard-clamp all path updates to the configured bounds.

**Exit criteria:** The initial pose and every returned waypoint remain inside all four configured ranges; near-limit motion is biased toward the range interior when redundant motion allows it; a target that cannot be reached within limits fails without commanding an invalid path. The repulsion margin and gain are numerically checked on limit-focused cases before hardware motion is enabled.

## Stage 5 — Avoid self-collision between nonadjacent links

**Work:** Detect close approaches between nonadjacent physical arm-link centerlines using their closest segment points. Skip zero-length DH rows and any candidate pair containing a zero-length link; for this table, physical links 0 and 2 meet at the same joint and only links 0 and 3 are nonadjacent. Convert the separation direction through a relative point Jacobian into joint repulsion. Begin repulsion 8 mm before the hard minimum centerline separation, set by `kLinkSelfCollisionClearanceMillimeters` in `firmware/src/robot_model.h` (currently 40 mm). Check four points along each capped joint step and backtrack at the hard boundary; allow an already-violating starting pose to move outward without worsening any violating pair. Obstacle checks sample the three nonzero modeled centerline segments (base-to-frame 1, frame 2-to-3, and frame 3-to-4); the second DH row has zero translation.

**Exit criteria:** The link model includes the relevant arm geometry and clearance; tested plans do not cross or violate that clearance, and difficult or already-intersecting configurations fail or recover safely. Validate the self-collision term against representative paths before enabling hardware motion.

## Stage 6 — Add a PC-side path visualization

**Work:** Adapt the supplied `VizScene` to display the four-link arm, goal, obstacle, end-effector trace, and animated planned path. The firmware emits versioned CSV path records over USB serial; the PC viewer reads and renders them. A host-only C++ runner in `firmware/host_planner/` calls the same planner and scenario sources, writes those records to CSV, and lets the viewer show paths without a Teensy.

**Exit criteria:** The viewer reproduces complete received joint paths and scenario geometry, and its displayed arm positions agree with the firmware DH model. Build and run the host planner for all four scenarios, inspect converged and failed paths, and separately verify serial transfer on the target computer when the Teensy is available.

## Stage 7 — Bring up the servo interface independently

**Work:** Use `firmware/joint_angle_console/` to command servo shaft angles directly over serial for setup, assembly, accuracy checks, and selecting a home pose. The confirmed mapping is 500 µs for 0° and 2500 µs for 180°. Confirm each mounted joint's DH q direction and safe q limits; the console reports commanded targets, not measured angles. The narrow-window project in `firmware/calibration/` remains available for small one-joint direction checks.

**Exit criteria:** All four servos move in the intended direction within configured DH limits; home pose and startup behavior are confirmed, and the controller does not reset under expected loads.

## Stage 8 — Integrate goal and obstacle scenarios

**Work:** Port the four supplied goal positions, obstacle centers, and radii into the firmware scenario table and connect them to the obstacle-avoidance planner. These are compiled demo records; the firmware has no live coordinate-entry interface. Keep planner decisions observable through serial diagnostics.

**Exit criteria:** All four scenarios produce the expected obstacle-avoidance behavior against the Python reference, and non-converged plans are reported and never sent to the servos.

## Stage 9 — Integrate four-joint motion control

**Work:** Connect accepted decisions and target poses to all four servo outputs. Add movement limits, sequencing, and transition behavior required by the existing Python program. Test one joint at a time before coordinated movement.

**Exit criteria:** Coordinated commands produce the expected joint behavior without exceeding calibrated limits or causing abrupt startup motion.

## Stage 10 — Verify timing and robustness

**Work:** Measure planner and servo update timing on the Teensy. Check that button debounce, scenario selection, serial diagnostics, and servo updates do not block the demo beyond the agreed requirement. Exercise repeated button presses and long-running operation.

**Exit criteria:** Timing and fault behavior meet the project's stated requirements, with logs or measurements recorded for the tested cases.

## Stage 11 — End-to-end obstacle-avoidance validation

**Work:** Test the robot in a controlled, clear area with a spotter and safe motion limits. Exercise representative obstacle locations and no-obstacle paths. Compare observed behavior with the Python baseline and requirements.

**Exit criteria:** Required scenarios pass, remaining limitations are recorded, and no unexplained motion or reset occurs during the test set.

## Stage 12 — Finalize and hand off

**Work:** Document build/upload steps, board settings, pin map, power arrangement, calibration values, input format, known limitations, and recovery procedure. Confirm the source tree builds from a clean checkout using the documented workflow.

**Exit criteria:** Another project member can build, upload, and run the firmware from the written instructions; the attribution log records AI assistance, actual commands, and verification evidence.

## Stage tracking

| Stage | Status | Evidence / notes |
| --- | --- | --- |
| 0. Hardware and setup | In progress | Teensy 4.1, S51 servos, four scenarios, 40 mm model unit, D6 button, D2-D5 servo signals, tested 500/2500 µs pulse mapping, external 5 V supply, and common ground are documented. User reports calibration complete and latest firmware successful; upload/physical checks are not specified in that report. |
| 1. Python behavior | In progress | Planner and four-joint DH table reviewed. Python meter comment conflicts with the confirmed 40 mm/model-unit scale; hard-coded temporary obstacle Jacobians remain a model difference. |
| 2. Architecture | In progress | Four scenario records, button FSM, joint planner, servo controller, and orchestration files are separated. |
| 3. Logic port | In progress | Kinematics, model, obstacle planner, and same-source host runner are present. User confirms the latest firmware revision succeeded and all four latest scenarios passed. Comparison against Python reference cases remains to be documented. |
| 4. DH joint limits | In progress | User-reported ranges are configured; the planner applies a null-space limit-avoidance bias and clamps updates. Numerical validation remains open. |
| 5. Self-collision avoidance | In progress | Teammate's fix excludes zero-length DH links and the physically adjacent pair 0–2; only the nonadjacent physical pair 0–3 is checked for this model. Numerical and hardware validation remain. |
| 6. PC-side visualization | In progress | User confirms the latest four scenarios passed. The host planner and viewer are implemented; live serial transfer still needs hardware verification. |
| 7. Servo bring-up | In progress | User reports calibration complete; reported mapping, DH ranges, and q=0 home pose are configured. Latest firmware upload and motion check remain. |
| 8. Obstacle decisions | Complete | Four static goal/object/radius scenarios are implemented, and the user reports all four latest scenarios passed. There is no onboard sensing or serial coordinate input. |
| 9. Four-joint integration | In progress | Startup center-to-home sequence, planning, and trapezoidal path playback are connected. The latest firmware revision succeeded and all four scenarios passed per user report; physical motion verification is not specified. |
| 10. Timing and robustness | Not started | |
| 11. End-to-end validation | Not started | |
| 12. Finalize and hand off | In progress | Documentation and per-project READMEs are present. Presentation deliverables are maintained outside this code repository. Record exact build/scenario evidence and any hardware checks in the attribution log. |

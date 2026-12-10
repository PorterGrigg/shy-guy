# Teensy Firmware Runtime Guide

This guide explains what the translated Teensy program does from power-up through a button-selected demo. It connects the demo state machine, path planner, and servo controller so the firmware flow can be followed without reading every source file first.

## 1. Startup and home pose

When the Teensy starts, `main.cpp` prints firmware and arm-model information over USB serial. The shared DH home pose and joint limits are in `RobotConfig.h`; the servo pin, pulse, and direction mapping is in `ServoConfig.h`. Servo startup proceeds only when the home pose is confirmed and all four servo calibration entries are enabled.

When enabled, `ServoController::begin` checks the calibrated ranges, commands each servo to the midpoint of its configured joint range, waits briefly, and eases toward `kHomePose` over 50 smoothstep increments. It then waits for settling. Only after this startup sequence does `main.cpp` initialize the demo button state machine. The confirmed home vector is `[0, 0, 0, 0]` radians.

## 2. Selecting a demo

The momentary button connects Teensy pin D6 to ground. `DemoStateMachine` configures the pin as `INPUT_PULLUP`, treats LOW as pressed, and debounces changes for 35 ms. The first accepted press selects Test 0. Each later press advances to the next test; after Test 3, selection wraps to Test 0.

## 3. Loading the scenario

`DemoScenarios.cpp` stores four demo records. Each record contains a goal position, obstacle center, and obstacle radius in millimeters. There are no onboard sensors or serial coordinate parser in this version, so changing a scenario currently means editing its record and uploading firmware again.

`main.cpp` passes the selected record and the current remembered joint angles to `JointPlanner`. `JointPlanner.cpp` converts the three position values and obstacle radius from millimeters to the Python planner's model units. The agreed scale is 40 mm per model unit.

## 4. Planning a path

`planner.h` estimates the end-effector position from the four-joint DH model, compares it with the goal, and iteratively computes joint updates. The attraction term uses a damped Jacobian to reduce goal-position error. The obstacle term samples the three nonzero modeled link segments (base-to-frame 1, frame 2-to-3, and frame 3-to-4) and adds repulsion near the supplied spherical obstacle, using an 8 mm centerline buffer. Self-collision checks skip zero-length DH rows and compare only physical nonadjacent centerline segments. For the current DH table, links 0 and 2 meet at the same joint through the zero-translation second DH row, so the only nonadjacent physical pair is links 0 and 3. Repulsion begins 8 mm before the configured 40 mm hard clearance. Four checks along each capped joint-space step and backtracking keep already-safe pairs at or above 40 mm in the sampled model; if a starting pose is already inside the clearance, steps may improve but not worsen that pair distance. The centerline model does not include servo horns, brackets, or wiring, and the servos provide no measured positions. The planner also uses configured min/max q ranges to add a soft joint-limit repulsion inside the last 10% of each range. That bias is projected into the damped Jacobian's null space, while a hard clamp keeps q inside its configured range. Each joint change is capped at `pi/200` radians per planner iteration, and planning stops when the position error is within 4 mm or the 5001-iteration limit is reached.

The resulting path is a sequence of four-angle joint vectors in radians. If the planner fails or does not converge, `main.cpp` prints the status over serial and does not send that path to the servos.

## 5. Converting the path to servo commands

`ServoController` first checks every waypoint against the same configured joint-angle ranges used by the planner. If any waypoint is outside those ranges, it rejects the whole path before playback. For a valid path, it maps each angle linearly to the user-confirmed 500–2500 µs pulse range (0°–180°), applies the joint's direction-reversal setting when needed, and sends the pulse through the Teensy Servo library. The servo signal pins are D2-D5 for joints 1-4. Playback follows the path with a trapezoidal velocity profile, using a 20 ms command period, maximum joint speed of 0.785 rad/s, and maximum joint acceleration of 1.571 rad/s² by default. Short paths use a triangular profile.

## 6. Remembering joint positions

After a successful path, `main.cpp` stores the final commanded joint angles in `currentQ`. The next demo begins planning from those values, so button-selected demos continue from the previous demo's commanded finish pose.

Each servo closes its own position loop internally. The standard command connection does not return a measured joint angle to the Teensy, so `currentQ` records command history rather than sensor feedback. If the arm is moved manually or loses power, the stored command history may no longer match its physical pose.

## 7. Current implementation status

The four servo calibration entries are enabled, the configured home pose is `[0, 0, 0, 0]` radians, and the temporary bench override is disabled. The user reports the latest firmware revision succeeded and all four latest demo scenarios passed. A previously recorded run on an older revision reached `MaxIterations` for all four cases; that result is superseded by the user's report for the latest scenarios. Live serial telemetry and physical motion verification are tracked separately in the project handoff.

For the source-file crosswalk, see [`PYTHON-TO-TEENSY-FILE-MAP.md`](PYTHON-TO-TEENSY-FILE-MAP.md). For tracked milestones, see [`PYTHON-TO-TEENSY-STAGES.md`](PYTHON-TO-TEENSY-STAGES.md). For build and upload instructions, see [`UPLOAD-WORKFLOW.md`](UPLOAD-WORKFLOW.md).

The Teensy does not render a visualization itself. `firmware/host_viewer/path_viewer.py` adapts the supplied `previous code/visualization.py` viewer and reads versioned `PATH_BEGIN`, `PATH_Q`, and `PATH_END` records from USB serial. It animates the arm and draws the end-effector trace, goal, and obstacle. The viewer needs PySide6, PyQtGraph, Matplotlib, NumPy, and pyserial; install them from `firmware/host_viewer/requirements.txt`. The latest scenario pass status is reported by the user; see the handoff for the remaining live serial/hardware verification record.

For the ordered hardware bring-up and verification procedure, see [`Monday verification checklist.md`](Monday%20verification%20checklist.md).

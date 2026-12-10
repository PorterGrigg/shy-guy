# Python-to-Teensy code map

This guide explains how the Python prototype is divided across the Teensy 4.1 firmware. The port keeps path planning separate from demo selection and servo I/O. It is a translation guide, not a claim that the firmware has been built or hardware-validated.

## Python source to firmware files

| Python source or behavior | Teensy file(s) | What moved or changed |
| --- | --- | --- |
| `previous code/exam_robot.py` — `arm` DH model | `firmware/src/robot_model.h` | The four standard-DH rows are copied into a fixed-size C++ table. Lengths use the agreed scale of 40 mm per Python model unit. |
| `previous code/kinematics.py` — `dh2A`, `SerialArm.fk`, and position-Jacobian calculation | `firmware/src/kinematics.h` | Homogeneous DH transforms, forward kinematics, end position, and translational geometric Jacobian use fixed-size arrays and floats instead of NumPy matrices. |
| `previous code/submission.py` — `ik_position_improved` and `compute_robot_path` | `firmware/src/planner.h` | The planner computes an attraction update toward the goal, obstacle repulsion for sampled arm points, nonadjacent-link self-collision repulsion, a null-space joint-limit avoidance bias, hard joint bounds, capped joint updates, and a joint-space path. A bounded static buffer replaces Python's dynamically growing list. |
| `compute_robot_path(q_init, goal, obst_location, obst_radius)` inputs | `firmware/src/JointPlanner.cpp/.h`, `firmware/src/DemoScenarios.cpp/.h` | Demo records provide target, obstacle center, and radius in mm. `JointPlanner` converts those lengths to the Python planner's 40 mm units and passes in the starting joint angles. |
| User-supplied Python test cases 0–3 | `firmware/src/DemoScenarios.cpp` | The four selected test goals, obstacle centers, and radii are stored as button-selectable records. The first starts from the configured home pose; later runs start from the preceding run's last commanded endpoint. |
| Python `__main__` visualization loop and sample test selection | `firmware/src/DemoStateMachine.cpp/.h`, `firmware/src/main.cpp` | Visualization is replaced by a button-driven demo loop and serial status messages. A debounced button press selects the next scenario; after Test 3 the sequence wraps to Test 0. There is no serial coordinate parser yet. |
| `previous code/visualization.py` — `VizScene` desktop viewer | `firmware/host_viewer/path_viewer.py` and path telemetry in `firmware/src/main.cpp` | The PC viewer adapts the supplied PySide6/PyQtGraph scene, draws the arm/goal/obstacle/end-effector trace, and animates complete waypoint records from USB serial. It cannot run on the Teensy. |
| No Python equivalent — PWM hardware output | `firmware/src/ServoController.cpp/.h`, `firmware/src/ServoConfig.h`, `firmware/src/RobotConfig.h` | Each joint angle is range-checked and linearly mapped to the confirmed 500–2500 µs pulse range; per-joint direction reversal is supported. The controller validates the full path before sending pulses and plays it with a trapezoidal speed/acceleration profile. Pins are D2–D5; the shared DH limits and q=0 home pose live in `RobotConfig.h`. |
| Manual servo setup console | `firmware/joint_angle_console/` | Separate PlatformIO build accepts four comma-separated servo shaft angles in degrees over serial, maps 0–180° to 500–2500 µs, and reports the last commanded values. It does not run the planner or set DH/home calibration. |
| No Python equivalent — startup and hardware orchestration | `firmware/src/main.cpp`, `ServoController::begin` | On boot, after calibration and home confirmation, the controller commands the midpoint of each calibrated joint range, then steps toward `kHomePose`. The demo button state machine starts after this sequence. |

## Runtime flow

1. Teensy setup prints firmware and model information over USB serial.
2. Servo startup is allowed only when `kHomePoseConfirmed` and all four `ServoCalibration::calibrated` entries are true. The startup routine sends center commands, interpolates to `kHomePose` over 50 steps, then waits briefly for settling. The demo button is initialized afterward.
3. A debounced, active-low press on D6 advances the demo state. The first press selects Test 0.
4. `main.cpp` looks up the scenario and passes its mm coordinates and the current remembered joint angles to `JointPlanner`.
5. `JointPlanner` converts goal, obstacle center, and radius from mm into planner units. `planner.h` calculates a path using forward kinematics, a damped Jacobian attraction term, and sampled obstacle repulsion.
6. A failed or non-converged plan is reported over serial and is not sent to the servos. A successful path is checked against configured joint limits and converted to pulse widths before playback.
7. After playback, `main.cpp` stores the path's last commanded joint angles in `currentQ`. Those values seed the next demo. The standard servo command interface does not report a measured angle to the Teensy, so `currentQ` is command history rather than sensor feedback.

## Planner behavior carried over

- Goal-position tolerance: 4 mm (`0.1` model units at 40 mm per model unit).
- Attraction gain: `0.03`; damped-Jacobian constant: `0.1`.
- Obstacle repulsion gain: `0.2`; repulsion damping: `0.05`; collision buffer: `0.2` model units.
- Obstacle repulsion samples base-to-frame 1 and frame 2-to-3 at 20 divisions, plus frame 3-to-4 at 10 divisions; the second DH row has zero translation. The obstacle buffer is 8 mm.
- Each joint update is capped at `pi/200` radians; maximum planner iterations: 5001.
- Joint-limit avoidance uses the q bounds from `ServoConfig.h`. A soft repulsion starts inside 10% of each joint's configured range and is projected into the damped position-Jacobian null space; each update is also hard-clamped to the min/max q values. The margin and gain need numerical tuning and validation.
- Obstacle avoidance samples the three nonzero modeled centerline segments (base-to-frame 1, frame 2-to-3, and frame 3-to-4) against the obstacle sphere with an 8 mm buffer. The second DH row has zero translation.
- Self-collision avoidance skips zero-length DH rows and any pair containing a zero-length link. For this model, DH row 1 has zero translation; physical links 0 and 2 meet at the same joint and are adjacent. The only nonadjacent physical pair is links 0 and 3. A relative Jacobian begins repulsion 8 mm before the configured 40 mm hard centerline clearance from `kLinkSelfCollisionClearanceMillimeters` in `robot_model.h`; four samples along each capped joint step plus backtracking preserve the hard clearance. If the starting pose is already inside the clearance, steps may improve but not worsen that pair. This centerline model does not include servo horns, brackets, or wiring.
- Self-collision repulsion participates in convergence: if the goal tolerance is reached while a nonadjacent pair is still inside the modeled clearance, planning continues; if that condition remains unresolved at the iteration limit, the path is rejected.
- The port retains the Python routine's temporary obstacle Jacobian DH tables and its small aligned-x/y escape step. These are carried-over behaviors, not a new collision model.
- Paths use a fixed buffer of up to 5003 joint configurations instead of Python list growth.

## Current status and limits

- The user confirms the latest firmware revision succeeded and all four latest demo scenarios passed. A previously recorded four-scenario host run predates the latest changes and reached `MaxIterations` in every case; treat that as historical and superseded by the latest result.
- Servo pulse widths, joint-angle ranges, direction flags, and q=0 home pose are configured from user-reported measurements; the user reports calibration is complete. Live serial telemetry and physical-motion verification should be recorded separately if completed.
- No obstacle sensors are used. Scenario coordinates are fixed in firmware; changing them currently requires editing `DemoScenarios.cpp` and uploading new firmware.
- Python visualization, debug plotting, and NumPy/dynamic error handling are not part of the Teensy firmware.
- The 40 mm per model unit scale follows the user's clarification and differs from the Python comment that labels DH lengths as meters.
- The viewer protocol uses `PATH_BEGIN`, indexed `PATH_Q` rows, and `PATH_END`. Incomplete records are discarded. The viewer dependencies are installed and offline replay has been confirmed by the user; live serial telemetry on the Teensy remains unverified.

For the step-by-step runtime walkthrough, see [`FIRMWARE-RUNTIME-GUIDE.md`](FIRMWARE-RUNTIME-GUIDE.md). For stage completion and evidence, see [`PYTHON-TO-TEENSY-STAGES.md`](PYTHON-TO-TEENSY-STAGES.md). For board upload steps, see [`UPLOAD-WORKFLOW.md`](UPLOAD-WORKFLOW.md).

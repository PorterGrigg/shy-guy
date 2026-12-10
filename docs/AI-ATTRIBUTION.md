# AI attribution and workflow log

This log records AI-assisted work, meaningful project decisions, and commands used to build or upload the Teensy project. Entries distinguish proposed commands from commands that were actually run.

## 2026-12-04 — Project workflow setup

- **AI assistance:** Drafted the initial repository workflow instructions and attribution log structure at the user's request.
- **Files created:** `AGENTS.md`, `AI-ATTRIBUTION.md`.
- **Project details confirmed:** Intended target is a Teensy controlling four servo-driven joints for obstacle avoidance. The existing control code is in Python and is expected to be translated.
- **Details still to confirm:** Teensy model, servo models and pulse limits, obstacle sensor(s), power arrangement, and build/upload toolchain.
- **Commands run:** None. The PlatformIO commands in `AGENTS.md` are examples only; no board configuration, build, upload, or hardware test has been performed.
- **Review and verification:** Documentation reflects the project information shared so far. Hardware-specific instructions remain intentionally unspecified pending confirmed parts.

## Command history

Commands and verification outcomes are recorded with the dated work entries below. Commands shown in other project documents are usage instructions; they are not evidence that a build, upload, or hardware check has been performed.

## 2026-12-04 — Inspect Python planner and confirm inputs

- **User-provided details:** Teensy 4.1; four Smraza SG90 9g micro servos marked S51; no onboard sensors; the user supplies goal position and object position/radius, with the object as the obstacle.
- **AI assistance:** Reviewed `previous code/submission.py`, `kinematics.py`, `dynamics.py`, and the supplied `Robot_Code.zip` file list. The first inventory missed `previous code/exam_robot.py`; a later recursive search found it. It defines the planner's four-revolute-joint DH table. The hard-coded obstacle-link geometry still needs comparison against that model.
- **Files updated:** `docs/AGENTS.md`, `docs/UPLOAD-WORKFLOW.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** `Get-ChildItem` and `rg --files` to inventory source; `Get-Content` and `Select-String` to inspect Python code; PowerShell ZIP listing to check archive contents. These were host-side inspection commands. No firmware build, upload, or hardware test was performed.
- **Next inputs needed:** Confirm physical length units, coordinate entry method, initial/home joint pose, servo supply and wiring, and pin/calibration details.

## 2026-12-04 — Add the supplied arm model to firmware

- **AI assistance:** Transcribed the four DH rows from `previous code/exam_robot.py` into a fixed-size Teensy model header and displayed its nominal reach over serial. The model remains diagnostic only; servo motion is disabled pending confirmation that the file's meter label matches the physical robot.
- **Files created:** `firmware/src/robot_model.h`.
- **Files updated:** `firmware/src/main.cpp`, `docs/AGENTS.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** Read `previous code/exam_robot.py` and reviewed firmware/documentation files. No firmware build, upload, or hardware test was performed.

## 2026-12-04 — Start Teensy firmware scaffold

- **AI assistance:** Created a PlatformIO Teensy 4.1 project scaffold and a fixed-size C++ port of the Python standard-DH transform, forward kinematics, reach estimate, and position-only geometric Jacobian.
- **Files created:** `firmware/platformio.ini`, `firmware/src/main.cpp`, `firmware/src/kinematics.h`.
- **Scope of scaffold:** The serial startup message is diagnostic only. No servo pins, input protocol, DH model, planner, or motion commands are configured, so the firmware does not move the robot.
- **Commands run:** File read-back only. No PlatformIO build, test, upload, or hardware motion was performed.
- **Correction:** The arm model was found in `previous code/exam_robot.py` after this entry was drafted and is transcribed in `firmware/src/robot_model.h`. The remaining inputs are the coordinate entry convention, initial/home pose, servo supply and wiring, and pin/calibration details.

## 2026-12-04 — Confirm physical model scale

- **User-provided detail:** A DH length value of 4 corresponds to 160 mm and a value of 2 corresponds to 80 mm, establishing 40 mm per planner length unit.
- **AI assistance:** Corrected the firmware model comment and added millimeter-to-planner-unit conversion helpers. The original Python comment describing the DH lengths as meters is inconsistent with the confirmed physical scale.
- **Files updated:** `firmware/src/robot_model.h`, `firmware/src/main.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Next inputs needed:** Coordinate entry method and units, initial/home joint pose, servo supply and wiring, and pin/calibration details.

## 2026-12-04 — Port the obstacle-avoidance planner

- **AI assistance:** Added a fixed-size C++ planner that follows `compute_robot_path`: damped Jacobian attraction, the existing sampled repulsion calculation for the last two arm segments, `pi/200` per-joint update cap, 5001-iteration limit, and path-state storage. The planner uses the 40 mm model unit and the supplied DH model.
- **Files created:** `firmware/src/planner.h`.
- **Limitations recorded:** The port retains the Python planner's hard-coded intermediate obstacle Jacobians and its coverage of only the final two segments. It has not been compared numerically with Python and is not called by `main.cpp`; servo motion remains disabled.
- **Commands run:** Source/documentation read-back only. No build, test, upload, or hardware motion was performed.

## 2026-12-04 — Separate demo, planning, and servo modules

- **AI assistance:** Added a three-state demo scenario table, a debounced button state machine, a scenario-to-joint-planner wrapper, and a separate Servo-library output module with joint-angle/pulse calibration bounds. Connected these modules through `main.cpp`.
- **Demo data:** The first state uses the Python sample converted to millimeters. The other two states remain disabled until their goal/object/radius values are provided.
- **Hardware defaults:** Button pin 2 is a provisional active-low `INPUT_PULLUP` assignment. All servo outputs remain disabled because pins, pulse limits, joint limits, and the physical home pose are not confirmed.
- **Files created:** `firmware/src/DemoScenarios.h`, `DemoScenarios.cpp`, `DemoStateMachine.h`, `DemoStateMachine.cpp`, `JointPlanner.h`, `JointPlanner.cpp`, `ServoController.h`, `ServoController.cpp`, `ServoConfig.h`.
- **Files updated:** `firmware/src/main.cpp`, `docs/AGENTS.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** Source and documentation read-back only. No build, test, upload, or hardware motion was performed.

## 2026-12-04 — Upload workflow and conversion plan

- **AI assistance:** Drafted the upload workflow and staged Python-to-Teensy transformation plan at the user's request. Consulted PJRC and PlatformIO documentation for the upload workflow references.
- **Files created:** `UPLOAD-WORKFLOW.md`, `PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** No project build or upload commands were run. The PlatformIO commands in `UPLOAD-WORKFLOW.md` are documented workflow commands and await a confirmed board configuration.
- **Review and verification:** The workflow keeps board-specific settings open pending the exact Teensy model and toolchain. The conversion stages separate behavior capture, logic port, hardware bring-up, integration, and validation.

## 2026-12-04 — Add servo-path preflight

- **AI assistance:** Updated `ServoController::playPath` to validate every waypoint against all four calibrated joint ranges before sending the first servo pulse. This avoids starting a path that later exceeds a configured joint bound.
- **Files updated:** `firmware/src/ServoController.cpp`.
- **Commands run:** Read-back only. No build, test, upload, or hardware movement was performed.

## 2026-12-04 — Configure four button-selected demo cases

- **User-provided details:** Use Python test IDs 0, 1, 2, and 3 for the demo. The provided `test_init_pos` values for these cases are all zero joint angles.
- **AI assistance:** Converted each case's goal, obstacle center, and radius from 40 mm planner units into millimeters and populated four active button-selected scenario states. Sequential execution tracks the last commanded joint angles after the first home pose.
- **Files updated:** `firmware/src/DemoScenarios.h`, `firmware/src/DemoScenarios.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** Documentation/source read-back only. No build, test, upload, or physical motion was performed.

## 2026-12-05 — Confirm sequential demo starting pose

- **User decision:** Each button-selected demo begins from the finish pose of the preceding demo.
- **Implementation:** `main.cpp` already updates `currentQ` to the final commanded waypoint after a successful path; the next planner call uses that value as its initial configuration. Added a code comment and updated the stage plan to record the decision.
- **Files updated:** `firmware/src/main.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** No build, upload, or hardware motion was performed.

## 2026-12-05 — Record Teensy signal pins

- **User-provided details:** Demo button on D2; servo signals for joints 1-4 on D3-D6.
- **AI assistance:** Recorded the assignments in the button and servo configuration headers and the project workflow docs. Servo pulse and joint-angle calibration values remain disabled and unset.
- **Files updated:** `firmware/src/DemoStateMachine.h`, `firmware/src/ServoConfig.h`, `docs/UPLOAD-WORKFLOW.md`, `docs/AGENTS.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run:** Documentation/source updates only. No build, upload, or hardware test was performed.

## 2026-12-05 — Add a separate servo calibration project

- **AI assistance:** Created an independent PlatformIO firmware project that selects one joint at a time on D3-D6 and allows small serial pulse nudges around 1500 µs. The D2 demo button and demo/planner code are not included.
- **Safety behavior:** No servo attaches at boot. Each `step` is limited to 10 µs and the initial pulse window is bounded to 1450–1550 µs. Servo pins are detached on command; servo power must be removed separately for immediate stop.
- **Files created:** `firmware/calibration/platformio.ini`, `firmware/calibration/src/main.cpp`, `firmware/calibration/README.md`.
- **Files updated:** `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/UPLOAD-WORKFLOW.md`.
- **Commands run:** No build, upload, or hardware motion was performed.

## 2026-12-05 — Add a startup pose sequence

- **User decision:** At demo startup, command the four servos to a defined home pose; subsequent state tracking stores the last commanded joint angles.
- **AI assistance:** Updated `ServoController::begin` to validate the calibrated ranges, command each joint to the midpoint of its calibrated travel, wait briefly, then interpolate to `kHomePose` over 50 steps and wait for settling. Demo button polling is initialized after this startup sequence. The software pose remains a commanded-position record because the standard servo interface does not send measured angle telemetry.
- **Safety behavior:** Servo motion remains blocked until all calibration entries and `kHomePoseConfirmed` are set. The midpoint-to-home sequence only smooths commanded targets; it cannot guarantee the physical shaft trajectory if the actual starting position is unknown.
- **Files updated:** `firmware/src/ServoController.cpp`, `firmware/src/main.cpp`.
- **Commands run:** Source read-back only. No build, upload, or hardware motion was performed.

## 2026-12-05 — Document the Python-to-Teensy file mapping

- **AI assistance:** Added a runtime walkthrough and file-by-file mapping from the intended sources, `exam_robot.py`, `kinematics.py`, and `submission.py`, to the firmware modules. The mapping distinguishes firmware translation from planned hardware verification.
- **Files created:** `docs/PYTHON-TO-TEENSY-FILE-MAP.md`.
- **Files updated:** `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Commands run on host:** `Get-ChildItem docs; Get-ChildItem 'previous code'; Get-ChildItem firmware/src; Get-Content -Raw docs/PYTHON-TO-TEENSY-STAGES.md; Get-Content -Raw firmware/src/JointPlanner.cpp; Get-Content -Raw firmware/src/DemoScenarios.cpp; Get-Content -Raw firmware/src/DemoStateMachine.cpp; Get-Content -Raw firmware/src/ServoConfig.h; Get-Content -Raw firmware/src/robot_model.h; Get-Content -Raw firmware/src/main.cpp` — inspected the repository inventory and current runtime modules. Also read `previous code/submission.py`, `previous code/kinematics.py`, `firmware/src/planner.h`, `firmware/src/kinematics.h`, `firmware/src/ServoController.h`, `firmware/src/DemoScenarios.h`, and `firmware/src/DemoStateMachine.h` — traced the source-to-firmware mapping. No build, upload, or hardware test was performed.

## 2026-12-05 — Add the firmware runtime guide

- **AI assistance:** Wrote a reference walkthrough of startup interlocks, home motion, button-driven scenario selection, unit conversion, path planning, PWM playback, and remembered commanded angles. Linked the guide from the file map.
- **Files created:** `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Files updated:** `docs/PYTHON-TO-TEENSY-FILE-MAP.md`.
- **Commands run:** Documentation edits and read-back only. No build, upload, or hardware test was performed.

## 2026-12-05 — Add DH joint-limit avoidance to the planner

- **User decision:** Configure allowed joint-angle ranges in the robot's DH q coordinates; ranges may differ by joint and are not assumed to be 0–180 degrees. Bias planning away from those limits.
- **AI assistance:** Passed the min/max q ranges already held by each servo calibration into `PlannerInput`. Added soft repulsion inside 10% of each configured range, projected into the damped position-Jacobian null space, and hard-clamped the initial escape step and every iterative update. The demo skips planning until the calibrated servo controller is ready.
- **Files updated:** `firmware/src/kinematics.h`, `firmware/src/planner.h`, `firmware/src/JointPlanner.h`, `firmware/src/JointPlanner.cpp`, `firmware/src/ServoController.h`, `firmware/src/ServoConfig.h`, `firmware/src/main.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Commands run on host:** `Get-Content -Raw firmware/src/kinematics.h; Get-Content -Raw firmware/src/JointPlanner.h; Get-Content -Raw firmware/src/JointPlanner.cpp; Get-Content -Raw firmware/src/planner.h; Get-Content -Raw firmware/src/ServoConfig.h; Get-Content -Raw firmware/src/main.cpp; Get-Content -Raw docs/PYTHON-TO-TEENSY-FILE-MAP.md; Get-Content -Raw docs/AGENTS.md` — reviewed the existing interfaces and project workflow before editing. No build, numerical comparison, upload, or hardware movement was performed. The joint-limit margin and gain still need tuning and validation.

## 2026-12-05 — Add self-collision avoidance and visualization stage

- **User decision:** Repel nonadjacent links from one another; investigate desktop visualization of the path planned by the Teensy. The user will provide the Python visualization implementation and its helper files.
- **AI assistance:** Added closest-segment checks for nonadjacent link centerlines and a relative-Jacobian repulsion update. The planner keeps iterating if the goal is reached before self-clearance is restored and reports `SelfCollisionUnresolved` if it remains inside clearance. Recorded the current 0.2 model-unit (8 mm) centerline clearance as provisional because link thickness and attached hardware are not represented. Added a PC-side visualization stage for path data sent over USB serial.
- **Files updated:** `firmware/src/planner.h`, `firmware/src/main.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Commands run:** Source inspection and documentation updates only. No build, numerical comparison, upload, or hardware test was performed.

## 2026-12-05 — Inspect the supplied Python visualization

- **User-provided file:** `previous code/visualization.py`, which defines the desktop `VizScene` viewer.
- **AI assistance:** Identified PySide6, PyQtGraph OpenGL, Matplotlib, and NumPy as viewer dependencies. Updated the visualization stage to adapt the viewer on the PC and receive the actual planned path and scenario over USB serial; the serial record format and host integration remain to be designed.
- **Files updated:** `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Commands run on host:** `rg -n "^(class VizScene|class ArmMeshObject|    def (add_arm|add_marker|add_obstacle|update|hold|close)|from byu_robomanip|import )" 'previous code/visualization.py' 'previous code/submission.py' 'previous code/exam_robot.py'; Get-ChildItem 'previous code'` — identified the viewer API and files. `Get-Content -Raw 'previous code/visualization.py'; Get-Content 'previous code/submission.py' -TotalCount 18; Get-Content 'previous code/exam_robot.py' -TotalCount 60; Get-Content -Raw firmware/src/planner.h | Select-String -Pattern 'while \(|totalSelfCollisionRepulsion|finalPositionError' -Context 2,8` — read the viewer/model interface and reviewed the planner's self-collision loop. No viewer was built or run.

## 2026-12-05 — Centralize the 40 mm link clearance

- **User-provided geometry:** Use a 40 mm buffer as the minimum separation between link centerlines.
- **AI assistance:** Defined `kLinkSelfCollisionClearanceMillimeters` beside the DH model and made `planner.h` convert it to planner units using the existing scale. Updated the stage plan, file map, and runtime guide to identify the single setting.
- **Files updated:** `firmware/src/robot_model.h`, `firmware/src/planner.h`, `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Commands run:** Source and documentation edits only. No build, numerical comparison, upload, or hardware test was performed.

## 2026-12-05 — Implement the PC path viewer and Monday checklist

- **User request:** Continue Stage 6 and create an ordered checklist for the first day with the Teensy and robot.
- **AI assistance:** Added a nonblocking versioned CSV path stream to the firmware and a PC viewer that adapts `previous code/visualization.py`, reconstructs the DH arm, and animates complete waypoint records with the goal, obstacle, and end-effector trace. Added the Monday checklist with the calibration sketch's current narrow pulse-window limitation called out.
- **Files created:** `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/requirements.txt`, `firmware/host_viewer/README.md`, `docs/Monday verification checklist.md`.
- **Files updated:** `firmware/src/main.cpp`, `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`.
- **Commands run on host:** `rg -n "self\\.arm\\.|def (add_arm|add_marker|add_obstacle|update|hold)|class VizScene|class ArmMeshObject" 'previous code/visualization.py'; Get-Content 'previous code/visualization.py' | Select-Object -Skip 320 -First 45; Get-Content 'previous code/visualization.py' | Select-Object -Skip 570 -First 90; Get-Content -Raw firmware/calibration/README.md; Get-Content -Raw docs/UPLOAD-WORKFLOW.md | Select-Object -First 100` — inspected the viewer interface and existing hardware instructions. No dependencies installed, viewer run, build, upload, or hardware motion was performed.
## 2026-12-05 — Add bounded servo endpoint calibration

- **AI assistance:** Codex created a standalone Teensy calibration sketch that selects one servo at a time, starts with outputs detached, uses manual pulse increments, and requires explicit 100 µs bound widening from a conservative starting range.
- **Human input:** The project uses a Teensy 4.1, four Smraza S51 9g servos, and pins D3–D6; the servos have been confirmed to have 180° travel. Hardware remains unavailable for bench validation.
- **Review and verification:** Source was reviewed for bounded/manual-only movement, but the standalone sketch has not yet been compiled or tested on the Teensy.

## 2026-12-05 — Correct hardware pin map and pulse endpoints

- **Human input:** The user supplied the tested servo/button sketch and corrected the assignments: servo signals D2-D5, demo button D6; external 5 V servo supply with grounds tied together; 500 µs maps to 0° and 2500 µs maps to 180°.
- **AI assistance:** Updated firmware pin constants, provisional servo configuration pulse endpoints, calibration project pin messages, upload/runtime/stage/file-map documentation, and the Monday checklist. Added `docs/HARDWARE-PIN-MAP.md` as the current wiring record. Marked pulse endpoint discovery unnecessary; DH q limits, joint direction, and home pose are still open.
- **Review and verification:** The provided sketch's mapping was transcribed. Firmware and documents were searched for the previous pin assignments and corrected. The updated firmware has not yet been rebuilt or uploaded.
- **History note:** Earlier attribution entries record the previous provisional assignments as they were communicated at that time; the hardware map above and `docs/HARDWARE-PIN-MAP.md` are the current assignments.

## 2026-12-07 — Build the calibration direction-check firmware

- **AI assistance:** Added the missing `<cstdint>` include to `firmware/calibration/src/main.cpp` so `std::uint8_t` is declared.
- **Human verification:** The user built the `firmware/calibration/` PlatformIO project successfully for Teensy 4.1. PlatformIO generated `.pio/build/teensy41/firmware.hex`.
- **Status:** The firmware has not been uploaded or tested on the Teensy/robot. The separate optional endpoint-check project remains unbuilt after its Servo library dependency was added.

## 2026-12-07 — Add direct joint-angle serial console

- **AI assistance:** Created `firmware/joint_angle_console/` as a separate Teensy 4.1 PlatformIO project. It accepts exactly four comma-separated servo shaft angles in the 0–180° range, maps them to the confirmed 500–2500 µs endpoints, validates all values before commanding, starts with outputs detached, and reports commanded values rather than measured positions.
- **Human request:** The user wants a separate build for setting arm poses, checking servo motion, and assembling the robot at known servo angles.
- **Human verification:** The user built the new PlatformIO project successfully for Teensy 4.1.
- **Review and verification:** Project documentation was updated to explain the difference between servo shaft angles and DH q angles. The project has not yet been uploaded or tested on the robot.

## 2026-12-07 — Add offline host-viewer replay

- **AI assistance:** Added `--replay` and optional `--repeat` input to the PC viewer, reusing its existing serial CSV decoder. Added a sample version-1 path stream under `firmware/host_viewer/examples/` and documented offline launch instructions.
- **Human request:** The user wants to preview and test the PC viewer before the Teensy is available.
- **Review and verification:** The sample follows the firmware's `PATH_BEGIN`, indexed `PATH_Q`, and `PATH_END` format. The viewer has not yet been launched or exercised in this workspace; the sample path is illustrative and not planner-validated.

## 2026-12-07 — Document viewer virtual environment setup

- **Human input:** The viewer install attempt used `C:\LostApps\python.exe`, which has no `pip`; `numpy` was consequently unavailable to the viewer.
- **AI assistance:** Updated the viewer README to create and use a project-local Windows virtual environment, identify installed Python runtimes, and select the venv interpreter in VS Code. Added a local `.gitignore` for `.venv` and Python cache files.
- **Review and verification:** Python's Windows and venv documentation was consulted. Package installation and replay launch remain pending.

## 2026-12-07 — Add paced mock-live viewer input

- **AI assistance:** Added `--mock-live <path>` to feed sample protocol lines at a configurable interval through the same path decoder used by the viewer's `--port` serial mode. Documented the command and its limits: it checks incremental record reception and animation without exercising Windows COM access, USB, or firmware transmission.
- **Human verification:** The user launched the offline replay successfully and shared a screenshot of the viewer rendering the path.
- **Files updated:** `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/README.md`.
- **Review and verification:** Reviewed the source diff. The mock-live command has not yet been run; no Teensy, serial port, firmware build, or hardware motion was involved.
- **Correction:** The viewer already has live `--port COMx` support and the firmware already emits the matching versioned path records. The successful replay used a file source, so it did not test the serial port. The mock-live mode covers paced input through the shared decoder.

## 2026-12-07 — Enable temporary unloaded-servo bench profile

- **Human instruction:** The robot is not assembled; temporarily bypass the demo interlock to test the four servo outputs together.
- **AI assistance:** Added an explicit `kBenchServoTestMode` override, temporary q ranges of -90° to +90° (stored in radians), forward bench mapping, and the confirmed 500–2500 µs pulse range. The target q=0 maps to 1500 µs. Kept `kHomePoseConfirmed=false`; the firmware announces the temporary bench override at startup. Comments and handoff notes say to disable the override and replace the bench mapping before robot assembly.
- **Files updated:** `firmware/src/ServoConfig.h`, `firmware/src/main.cpp`, `docs/Monday handoff.md`.
- **Build verification:** `C:\Users\porte\.platformio\penv\Scripts\platformio.exe run -d firmware` succeeded for Teensy 4.1 and generated `firmware/.pio/build/teensy41/firmware.hex` (FLASH code 51,992 bytes; RAM1 variables 89,760 bytes; RAM2 variables 12,416 bytes).
- **Hardware status:** The firmware has not been uploaded or used to move the servos. Use only with unloaded, unattached servos.

## 2026-12-07 — Stream non-converged planner attempts to the viewer

- **User request:** When planning fails with `MaxIterations`, still show the attempted joint-angle path in the PC viewer.
- **AI assistance:** Added protocol version 2 with planner status, streamed up to 400 evenly spaced attempted joint states including the first and last, and added bounded serial backpressure. The firmware never executes a failed attempt. Updated the viewer to accept v1 and v2, label planner status, and draw non-converged attempts in red.
- **Files updated:** `firmware/src/main.cpp`, `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/README.md`.
- **Build verification:** `C:\Users\porte\.platformio\penv\Scripts\platformio.exe run -d firmware` succeeded for Teensy 4.1 and generated `firmware/.pio/build/teensy41/firmware.hex` (FLASH code 52,248 bytes; RAM1 variables 89,760 bytes; RAM2 variables 12,416 bytes).
- **Hardware/viewer status:** The updated firmware has not been uploaded. The viewer has not yet received this protocol v2 stream from the Teensy.

## 2026-12-07 — Improve goal visibility and replay speed

- **User request:** Make the goal easier to see and make path replay about twice as fast.
- **AI assistance:** Increased the goal marker radius from 0.1 to 0.3 model units (4 mm to 12 mm at the viewer scale) and reduced the default frame delay from 0.02 to 0.01 seconds per displayed joint state. Updated the host viewer README.
- **Files updated:** `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/README.md`.
- **Review and verification:** Source/documentation edits only; the updated viewer has not been launched in this turn.

## 2026-12-07 — Set planner goal tolerance to 4 mm

- **User decision:** Use a 4 mm endpoint tolerance at the project's 40 mm/model-unit scale.
- **AI assistance:** Replaced the planner's `1e-4` model-unit goal threshold (0.004 mm) with a named 4 mm value converted to 0.1 model units. The independent modeled 40 mm nonadjacent-link clearance requirement remains active.
- **Files updated:** `firmware/src/planner.h`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`.
- **Build verification:** `C:\Users\porte\.platformio\penv\Scripts\platformio.exe run -d firmware` succeeded for Teensy 4.1 and generated `firmware/.pio/build/teensy41/firmware.hex` (FLASH code 52,248 bytes; RAM1 variables 89,760 bytes; RAM2 variables 12,416 bytes). The new build has not been uploaded or evaluated on the arm.

## 2026-12-07 — Expand obstacle links and harden self-collision clearance

- **User decisions:** Include links 2–4 in obstacle checks. Begin self-collision repulsion 8 mm before the 40 mm clearance and enforce 40 mm as a hard planner boundary.
- **AI assistance:** Expanded obstacle checks to the three nonzero DH centerline segments (base-to-frame 1, frame 2-to-3, frame 3-to-4; DH row 2 has zero translation); widened self-collision repulsion to the 48 mm zone; added four clearance checks along each capped joint step and backtracking so safe planner steps preserve 40 mm. If a start pose is already inside clearance, the step guard allows improvement but prevents worsening pair distances. Updated the runtime guide, file map, and Stage 5 description.
- **Files updated:** `firmware/src/planner.h`, `firmware/src/robot_model.h`, `docs/FIRMWARE-RUNTIME-GUIDE.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Build verification:** `C:\Users\porte\.platformio\penv\Scripts\platformio.exe run -d firmware` succeeded for Teensy 4.1 and generated `firmware/.pio/build/teensy41/firmware.hex` (FLASH code 54,872 bytes; RAM1 variables 89,760 bytes; RAM2 variables 12,416 bytes).
- **Validation status:** No numerical path tests or robot-motion validation were performed. Upload and inspect attempted paths before enabling assembled-robot motion.

## 2026-12-07 — Add host-side planner runner for offline tuning

- **User request:** Run and visualize the actual firmware planner on a PC without the Teensy so planner convergence can be tuned before hardware is available.
- **AI assistance:** Added `firmware/host_planner/main.cpp` to call the same `JointPlanner`, `planner.h`, demo scenario table, home pose, and joint limits as firmware. It writes protocol-v2 CSV records, including non-converged attempts, for the existing viewer. Added PowerShell and MSYS2 UCRT64 build scripts plus a run/view script and setup instructions.
- **Shared configuration:** Added `firmware/src/RobotConfig.h` for the confirmed DH home pose and joint limits, and made `ServoConfig.h` use those shared ranges to prevent host/firmware limit drift. Increased the viewer's completed-record queue so one replay file can carry all four demo scenarios.
- **Files updated:** `firmware/src/RobotConfig.h`, `firmware/src/ServoConfig.h`, `firmware/host_planner/main.cpp`, `firmware/host_planner/build_host_planner.ps1`, `firmware/host_planner/build_host_planner.sh`, `firmware/host_planner/run_and_view.ps1`, `firmware/host_planner/README.md`, `firmware/host_planner/.gitignore`, `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/README.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`.
- **Build and verification:** Installed MSYS2 UCRT64 GCC after approval. The sandbox could not start GCC's helper process, so the successful host build was run outside the sandbox using the UCRT64 login shell and project-local temporary files. The runner produced all four scenarios and wrote `firmware/host_viewer/examples/planner_paths.csv`. Each reached `MaxIterations` at 5,001 iterations; final endpoint errors were 174.115 mm, 184.842 mm, 53.561 mm, and 44.369 mm for Tests 0–3 respectively. Launched the replay viewer for the generated records. No Teensy build, upload, or hardware motion was performed.

## 2026-12-08 — Integrate teammate's planner and demo updates

- **Human input:** The user asked to inspect and integrate the remote `claudbranch`, which contained bug fixes and new demo goals.
- **Branch changes reviewed:** Fast-forwarded local `main` to `origin/claudbranch` at `74f7ecf`. Integrated new demo coordinates, smoothstep startup easing, trapezoidal path playback, and an initial zero-length DH-row self-collision exclusion.
- **AI review correction:** The branch excluded pairs separated by a zero-length DH row but still counted pairs where a candidate link itself had zero length. Updated `planner.h` to skip any self-collision pair containing a degenerate centerline, leaving only physical nonadjacent links 0 and 3 for this DH table. Confirmed `main.cpp` uses `playPath` with default parameters and found no other call sites.
- **Documentation:** Updated the runtime guide, file map, stage tracking, and this attribution log. The generated viewer CSV and ignored host executable still reflect the earlier goals and planner; regenerate after rebuilding the host runner.
- **Build status:** No firmware or host build was run after this integration. No tests, Teensy upload, or hardware motion were performed.

## 2026-12-08 — Match viewer animation to servo playback

- **User request:** Speed up the visualization to match the robot, which completes its motion in about 3 seconds.
- **AI assistance:** Changed the viewer's default animation from a fixed delay per waypoint to a 60 FPS elapsed-time animation that mirrors the firmware's trapezoidal joint-space profile (0.785 rad/s maximum joint speed and 1.571 rad/s² acceleration). Kept `--frame-delay` as an optional legacy override and updated the viewer instructions.
- **Files updated:** `firmware/host_viewer/path_viewer.py`, `firmware/host_viewer/README.md`.
- **Review and verification:** Compared the viewer's path-length metric, triangular/trapezoidal timing, and interpolation against `ServoController::playPath()`. No viewer run, tests, firmware/host build, Teensy upload, or hardware motion was performed.
- **Commands run:** PowerShell `Get-Content` and `Select-String` to inspect the firmware playback implementation and viewer documentation; `rg -n` to locate the affected documentation entries; `git status --short` to inspect the workspace state.

## 2026-12-08 — Set joint 4 home shaft angle to 155 degrees

- **User decision:** Set joint 4's servo shaft angle at the DH home pose to 155° instead of 160°.
- **AI assistance:** Kept the DH home angles and joint limits unchanged. Reduced joint 4's active maximum PWM endpoint from 2500 µs to 2437 µs; with the reversed mapping and existing −20° to 160° DH range, DH `q=0` rounds to 2222 µs (about 155° on the confirmed 500–2500 µs, 0–180° servo scale). Updated the calibration completion note and configuration comments.
- **Files updated:** `firmware/src/ServoConfig.h`, `docs/Calibration completion note.md`.
- **Review and verification:** Checked the linear mapping calculation. No firmware build, servo test, or hardware motion was performed; verify joint 4's commanded 155° pose on the unloaded servo before assembled-robot motion.

## 2026-12-10 — Prepare documentation for submission

- **AI assistance:** Replaced the root README template with a project overview, current status, hardware summary, repository map, build/run instructions, and documentation index. Removed the team names/roles section at the user's request. Updated the upload guide, stage tracker, runtime guide, source map, and project handoff to record the user-confirmed latest firmware success and four passing scenarios. Clarified that presentation deliverables are maintained outside this repository.
- **Files updated:** `README.md`, `docs/UPLOAD-WORKFLOW.md`, `docs/PYTHON-TO-TEENSY-STAGES.md`, `docs/FIRMWARE-RUNTIME-GUIDE.md`, `docs/PYTHON-TO-TEENSY-FILE-MAP.md`, `docs/Monday handoff.md`, `docs/Calibration completion note.md`, `docs/AI-ATTRIBUTION.md`.
- **Review:** Read project READMEs, current source/configuration, and submission-facing documentation; searched for unresolved placeholders and stale status claims. Per user clarification, presentation deliverables were moved outside this code repository.
- **Verification:** The user reports the latest firmware revision succeeded and all four latest demo scenarios passed. Documentation consistency and local links were reviewed. No additional firmware build, host build, automated test, upload, or hardware motion was performed during this documentation pass.

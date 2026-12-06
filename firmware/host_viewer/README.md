# Teensy path viewer

This PC-side program reads complete path records from the Teensy USB serial port and animates the four-joint DH arm with the project's `previous code/visualization.py` viewer. It also draws the goal, spherical obstacle, and end-effector trace. The Teensy computes the path; the PC renders it.

## Install and run

From this directory, install the listed Python packages in a virtual environment, then run:

```powershell
python -m pip install -r requirements.txt
python path_viewer.py --port COM5
```

Replace `COM5` with the Teensy's port. Close PlatformIO/Arduino Serial Monitor first because the viewer needs exclusive access to that port. `--baud` defaults to 115200 and `--frame-delay` defaults to 0.02 seconds.

## Serial format

The firmware streams a versioned CSV record after a successful plan:

```text
PATH_BEGIN,1,<scenario>,<count>,<goal-x-mm>,<goal-y-mm>,<goal-z-mm>,<obstacle-x-mm>,<obstacle-y-mm>,<obstacle-z-mm>,<radius-mm>
PATH_Q,<index>,<q1-rad>,<q2-rad>,<q3-rad>,<q4-rad>
...
PATH_END
```

The viewer ignores ordinary firmware diagnostics. It discards incomplete records, which can occur if the USB transmit buffer has no reader. The firmware checks available transmit space before each line so telemetry will not wait indefinitely for a viewer.

## Current limits

- Servo output still requires the four calibrated `ServoConfig.h` entries and a confirmed home pose. The demo currently skips planning while the servo controller is not ready, so actual Teensy-generated paths are available after those settings are completed.
- The viewer's arm model uses the same four DH rows and 40 mm planner scale as `robot_model.h`.
- The viewer uses the supplied PySide6/PyQtGraph implementation. Its dependencies and serial connection have not been installed or verified in this workspace.

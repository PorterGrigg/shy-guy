# Teensy path viewer

This PC-side program reads complete path records from the Teensy USB serial port and animates the four-joint DH arm with the project's `previous code/visualization.py` viewer. It also draws the goal, spherical obstacle, and end-effector trace. The Teensy computes the path; the PC renders it.

## Install and run

From this directory (`firmware/host_viewer`), create a project-local virtual
environment and install the listed packages into it. On current Windows Python
Install Manager, `py list` shows installed runtimes; with the legacy launcher,
use `py -0p`. Then run:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Use the same virtual-environment Python for the live viewer:

```powershell
.\.venv\Scripts\python.exe path_viewer.py --port COM5
```

Replace `COM5` with the Teensy's port. Close PlatformIO/Arduino Serial Monitor first because the viewer needs exclusive access to that port. `--baud` defaults to 115200 and `--frame-delay` defaults to 0.01 seconds per displayed joint state, about twice the previous animation speed.

## Offline replay without a Teensy

To preview the GUI and exercise the same CSV record parser using a sample file,
run this from the `firmware/host_viewer/` directory:

```powershell
.\.venv\Scripts\python.exe path_viewer.py --replay examples/sample_path.csv --repeat
```

The sample contains one complete `PATH_BEGIN`/`PATH_Q`/`PATH_END` record. Use
`--repeat` to replay it continuously; without that option it plays once and
leaves the viewer window open. `--replay-interval` sets the pause between loops
in seconds. The sample joint path is illustrative input for checking parsing
and animation only; it is not a path generated or validated by the planner.

If `python -m pip` reports `No module named pip`, that `python.exe` is not a
pip-enabled interpreter. Use `py list` (or legacy `py -0p`) to find an installed
Python runtime and create `.venv` with it. If no runtime is listed, install a
full Python Windows runtime with the standard `venv` and `ensurepip` components,
then recreate `.venv`. In VS Code, select `.venv\Scripts\python.exe` with
**Python: Select Interpreter** if you use the Run button or debugger.

## Mock live stream without a Teensy

To feed the sample records to the viewer gradually, as if they were arriving
over USB serial, run:

```powershell
.\.venv\Scripts\python.exe path_viewer.py --mock-live examples/sample_path.csv --repeat
```

This mode feeds one CSV line at a time into the viewer's same path-record
decoder used by `--port`. `--mock-line-interval` controls the delay between
lines in seconds (default: 0.02). This exercises incremental path reception
and display without a board or COM port; it does not test Windows serial-port
opening, USB communication, or firmware transmission. Use `--repeat` to
continuously replay the mock stream.

## Serial format

The firmware streams a versioned CSV record for a converged plan or a failed
planner attempt that produced at least one joint state. Version 2 includes the
numeric planner status before the goal coordinates:

```text
PATH_BEGIN,2,<scenario>,<count>,<planner-status>,<goal-x-mm>,<goal-y-mm>,<goal-z-mm>,<obstacle-x-mm>,<obstacle-y-mm>,<obstacle-z-mm>,<radius-mm>
PATH_Q,<index>,<q1-rad>,<q2-rad>,<q3-rad>,<q4-rad>
...
PATH_END
```

The viewer also accepts version 1 records, including the supplied sample file.
Status 1 is `Converged`; status 2 is `MaxIterations`. Other values match the
`PlannerStatus` enum in `firmware/src/planner.h`. Failed attempts are drawn in
red, labeled as not converged, and are not executed by the servos. To keep a
long attempt responsive, the Teensy sends at most 400 evenly spaced samples,
including the first and last attempted joint states. Keep the viewer connected
to the Teensy's USB serial port while pressing the demo button.

The viewer ignores ordinary firmware diagnostics and discards incomplete path
records. The firmware waits briefly for transmit space per line, then abandons
telemetry if the host is not reading; it does not wait indefinitely.

## Current limits

- The firmware can stream a non-converged attempt for visualization, but it only commands servos for converged plans. The current firmware bench override is for unattached servos only; it is not robot calibration.
- The viewer's arm model uses the same four DH rows and 40 mm planner scale as `robot_model.h`.
- The viewer uses the supplied PySide6/PyQtGraph implementation. Install the listed dependencies before running either live serial mode or offline replay. Offline replay does not need a Teensy or COM port.

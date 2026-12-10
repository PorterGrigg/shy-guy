# Shy Guy — ME 537 Robotics

Shy Guy is a four-joint robot-arm project for ME 537 Robotics. A Teensy 4.1 runs a fixed set of obstacle-avoidance demonstrations using a Denavit–Hartenberg (DH) arm model. A button selects the next demo; a PC viewer can display the planned arm path, goal, and spherical obstacle. The project also includes a native PC runner that builds paths with the same C++ planner used by the firmware.

## Project status

The latest firmware revision was confirmed successful, and all four latest demo scenarios were confirmed to pass. The host planner and viewer, plus standalone servo setup sketches, are also included. See [project status and verification stages](docs/PYTHON-TO-TEENSY-STAGES.md) and the [calibration record](docs/Calibration%20completion%20note.md).

## Hardware and behavior

- **Controller:** Teensy 4.1; PlatformIO with the Arduino framework (`board = teensy41`).
- **Actuators:** Four Smraza SG90 9g micro servos marked S51.
- **Signals:** Joints 1–4 use D2–D5; the active-low demo button uses D6 and connects to ground when pressed.
- **Power:** Servos use a separate 5 V supply with its ground connected to Teensy ground. Do not power servos from a Teensy pin.
- **Pulse mapping:** 500 µs corresponds to 0° and 2500 µs to 180° on the tested servo shaft mapping. DH joint coordinates are mapped per joint; joint 4 uses a reduced 2437 µs upper pulse endpoint so q=0 corresponds to about 155°.
- **Model scale:** One planner length unit is 40 mm. Demo goals, obstacle centers, and obstacle radii are stored in millimeters in firmware and converted for planning.
- **Inputs:** Four demo records are compiled into the firmware and selected by button presses. There are no onboard sensors or live coordinate-entry interface in the demo firmware.

See the [hardware pin and servo map](docs/HARDWARE-PIN-MAP.md) and [firmware runtime guide](docs/FIRMWARE-RUNTIME-GUIDE.md) before hardware setup.

## Repository map

| Path | Purpose |
| --- | --- |
| `firmware/src/` | Teensy demo firmware, DH kinematics, path planner, scenarios, and servo playback |
| `firmware/host_planner/` | Native PC build of the same C++ planner and scenarios |
| `firmware/host_viewer/` | PySide6/PyQtGraph path viewer, replay samples, and Python dependencies |
| `firmware/joint_angle_console/` | Standalone serial console for direct servo shaft-angle setup |
| `firmware/calibration/` | Standalone narrow-window one-joint direction-check sketch |
| `firmware/calibration_endpoint/` | Standalone bounded pulse-check sketch |
| `previous code/` | Python prototype, DH model, visualization, and earlier project files |
| `docs/` | Hardware/setup references, runtime and source maps, verification checklist, stage tracking, and AI attribution log |

Each firmware subproject has its own README. Build or upload only the project folder named in that guide; uploading a calibration project replaces the currently installed firmware.

## Build and run

### Teensy firmware

Open `firmware/` as the PlatformIO project in VS Code. Build with PlatformIO (**Build** or `pio run` from that directory). Upload only after reviewing the pin map and verification checklist; use **Upload** or `pio run --target upload`. The serial output is 115200 baud. Full instructions and troubleshooting are in [Upload Workflow](docs/UPLOAD-WORKFLOW.md).

### Host planner

On Windows, install MSYS2 with the UCRT64 GCC package as described in [Host Planner README](firmware/host_planner/README.md), then run from the repository root:

```powershell
& ".\firmware\host_planner\build_host_planner.ps1"
& ".\firmware\host_planner\host_planner.exe" --all --output ".\firmware\host_viewer\examples\planner_paths.csv"
```

The runner returns a nonzero exit code if any selected scenario fails to converge. Review its status and endpoint error; a generated attempted path is for inspection and does not indicate success.

### PC path viewer

From `firmware/host_viewer/`, create a virtual environment and install dependencies:

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

Replay the host planner output with:

```powershell
.\.venv\Scripts\python.exe path_viewer.py --replay examples/planner_paths.csv
```

For live viewing, close any serial monitor using the Teensy port, then run `.\.venv\Scripts\python.exe path_viewer.py --port COM5` with the correct COM port. See [Host Viewer README](firmware/host_viewer/README.md) for replay formats and options.

## Documentation index

- [Hardware pins and servo signal map](docs/HARDWARE-PIN-MAP.md)
- [Firmware runtime guide](docs/FIRMWARE-RUNTIME-GUIDE.md)
- [Python-to-Teensy source map](docs/PYTHON-TO-TEENSY-FILE-MAP.md)
- [Development stages and current verification status](docs/PYTHON-TO-TEENSY-STAGES.md)
- [Upload workflow](docs/UPLOAD-WORKFLOW.md)
- [Calibration record](docs/Calibration%20completion%20note.md)
- [Verification checklist](docs/Monday%20verification%20checklist.md)
- [AI attribution and change log](docs/AI-ATTRIBUTION.md)

AI-assisted implementation and documentation are recorded in [AI Attribution](docs/AI-ATTRIBUTION.md). Presentation deliverables are maintained outside this code repository.

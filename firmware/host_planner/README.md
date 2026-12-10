# Host-side planner runner

This runner executes the **same C++ planner source** used by the Teensy. It
does not include Arduino or Servo code, so it can generate planner paths on a
PC with no board, USB connection, or servo power. It writes the same version 2
CSV path records read by `host_viewer/path_viewer.py`.

The DH joint limits and home pose come from `firmware/src/RobotConfig.h`, which
is also used by the Teensy servo configuration. The demo locations come from
`firmware/src/DemoScenarios.cpp`. Algorithm tuning remains in
`firmware/src/planner.h`.

## Compiler

The PlatformIO Teensy toolchain creates ARM firmware and cannot run as a
Windows PC program. Install [MSYS2](https://www.msys2.org/) to the default
`C:\msys64` folder. Open the **MSYS2 UCRT64** terminal from the Start menu and
update its package database:

```sh
pacman -Syu
```

If the update closes the terminal, reopen UCRT64 and repeat the update command
until it reports that there is nothing to update. Then install GCC:

```sh
pacman -S --needed mingw-w64-ucrt-x86_64-gcc
```

From the project root, build through the MSYS2 UCRT64 login shell:

```powershell
& ".\firmware\host_planner\build_host_planner.ps1"
```

The script sets `MSYSTEM=UCRT64` and starts a login shell so GCC's helper
processes inherit the UCRT64 DLL search path. If MSYS2 is installed somewhere
other than `C:\msys64`, pass its root folder:

```powershell
& ".\firmware\host_planner\build_host_planner.ps1" -MsysRoot "D:\tools\msys64"
```

The build script writes `host_planner.exe` beside itself and statically links
the GCC runtime so the runner can launch from PowerShell without additional
MSYS2 DLL path setup.

## Run all four demo scenarios

From the project root:

```powershell
& ".\firmware\host_planner\host_planner.exe" --all --output ".\firmware\host_viewer\examples\planner_paths.csv"
```

Scenarios begin at the confirmed DH home pose. After a converged scenario, the
next one starts at that plan's final joint pose, matching the firmware. A
failed plan is written as a red attempted path for inspection and does not
change the starting pose for the next scenario, because the firmware does not
command servos for failed plans.

To run one scenario from home:

```powershell
& ".\firmware\host_planner\host_planner.exe" --scenario 1 --output ".\firmware\host_viewer\examples\planner_paths.csv"
```

To test a custom starting pose, supply four comma-separated DH joint angles in
radians:

```powershell
& ".\firmware\host_planner\host_planner.exe" --scenario 1 --initial-q "0,0,0,0" --output ".\firmware\host_viewer\examples\planner_paths.csv"
```

The runner reports each status, iteration count, path length, and final
position error. It returns exit code 1 if any selected scenario fails to
converge, while still writing any attempted paths that the planner produced.

## View the generated paths

After generating the file, run:

```powershell
& ".\firmware\host_viewer\.venv\Scripts\python.exe" ".\firmware\host_viewer\path_viewer.py" --replay ".\firmware\host_viewer\examples\planner_paths.csv"
```

Or generate and open the viewer with one command after building:

```powershell
& ".\firmware\host_planner\run_and_view.ps1"
```

Keep the output path inside the viewer's `examples` folder so it stays out of
the PlatformIO firmware build. The path viewer's existing sample replay still
works independently of this runner.

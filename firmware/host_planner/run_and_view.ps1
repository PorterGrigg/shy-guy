$ErrorActionPreference = "Stop"
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$runner = Join-Path $PSScriptRoot "host_planner.exe"
$viewer = Join-Path $projectRoot "firmware\host_viewer\path_viewer.py"
$python = Join-Path $projectRoot "firmware\host_viewer\.venv\Scripts\python.exe"
$paths = Join-Path $projectRoot "firmware\host_viewer\examples\planner_paths.csv"

if (-not (Test-Path -LiteralPath $runner)) {
    throw "Host planner executable not found. Build it with build_host_planner.ps1 first."
}
if (-not (Test-Path -LiteralPath $python)) {
    throw "Viewer virtual environment not found at $python. Follow firmware/host_viewer/README.md to set it up."
}

& $runner --all --output $paths
$plannerExitCode = $LASTEXITCODE
if (-not (Test-Path -LiteralPath $paths)) {
    throw "Planner did not create the expected path file: $paths"
}

& $python $viewer --replay $paths
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
exit $plannerExitCode

param(
    [string]$MsysRoot = "C:\msys64"
)

$ErrorActionPreference = "Stop"
$bashPath = Join-Path $MsysRoot "usr\bin\bash.exe"
$cygpathPath = Join-Path $MsysRoot "usr\bin\cygpath.exe"
$shellScript = Join-Path $PSScriptRoot "build_host_planner.sh"
$buildTemp = Join-Path $PSScriptRoot ".build-tmp"

if (-not (Test-Path -LiteralPath $bashPath)) {
    throw "MSYS2 bash was not found at $bashPath. Install MSYS2 or pass -MsysRoot."
}

$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$shellScriptPosix = (& $cygpathPath -u $shellScript).Trim()
$buildTempPosix = (& $cygpathPath -u $buildTemp).Trim()
New-Item -ItemType Directory -Path $buildTemp -Force | Out-Null
$env:MSYSTEM = "UCRT64"
$env:CHERE_INVOKING = "yes"

# A login shell initializes UCRT64's PATH and DLL search path before GCC starts.
& $bashPath -lc "export TMPDIR='$buildTempPosix' TMP='$buildTempPosix' TEMP='$buildTempPosix'; bash '$shellScriptPosix'"
if ($LASTEXITCODE -ne 0) {
    throw "Host planner compilation failed with exit code $LASTEXITCODE."
}

$output = Join-Path $PSScriptRoot "host_planner.exe"
Write-Host "Built $output"

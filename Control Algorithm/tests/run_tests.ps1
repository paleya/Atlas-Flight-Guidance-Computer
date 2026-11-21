# Build and run the control-algorithm and EKF host tests on Windows (needs gcc on PATH, e.g. MinGW-w64).
# Usage, from the repository root:  powershell -ExecutionPolicy Bypass -File "Control Algorithm\tests\run_tests.ps1"
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$out = Join-Path ([System.IO.Path]::GetTempPath()) 'atlas_fin_control_tests.exe'
& gcc -std=c11 -O1 -Wall -Wextra -Werror `
    -I (Join-Path $root 'Control Algorithm') -I (Join-Path $root 'State Estimation') -I (Join-Path $root 'Control Algorithm\tests') `
    (Join-Path $root 'Control Algorithm\tests\test_fin_control.c') `
    (Join-Path $root 'Control Algorithm\tests\test_ekf.c') `
    (Join-Path $root 'Control Algorithm\tests\sim_rocket.c') `
    (Join-Path $root 'Control Algorithm\atlas_fin_control.c') `
    (Join-Path $root 'Control Algorithm\atlas_attitude_controller.c') `
    (Join-Path $root 'State Estimation\atlas_ekf.c') `
    -lm -o $out
if ($LASTEXITCODE -ne 0) { throw "Compilation failed ($LASTEXITCODE)" }
& $out
exit $LASTEXITCODE

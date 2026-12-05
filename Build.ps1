param(
    [ValidateSet('all','flight','recorder','ground','host')] [string]$Role='all',
    [string]$Python='python'
)
$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $Role = $Role.ToLowerInvariant()
    if ($Role -eq 'flight') { $Role = 'recorder' }
    $pythonVersion=& $Python -c 'import sys; print(sys.version_info.major*100+sys.version_info.minor)'
    if ($LASTEXITCODE -or [int]$pythonVersion -lt 310) { throw 'Python 3.10+ is required. Supply -Python with its executable path.' }
    $pythonExe=& $Python -c 'import sys; print(sys.executable)'
    if ($Role -eq 'all' -or $Role -eq 'host') {
        $nodeVersion=& node --version
        if ($LASTEXITCODE -or $nodeVersion -notmatch '^v(\d+)\.' -or [int]$Matches[1] -lt 20) { throw 'Node.js 20+ is required for the dashboard verification suites.' }
    }
    if ($Role -ne 'host' -and !(Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue)) {
        $bundled = Get-ChildItem -Path "$env:LOCALAPPDATA\stm32cube\bundles\gnu-tools-for-stm32\*\bin\arm-none-eabi-gcc.exe" -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
        if (!$bundled) { throw 'Install Arm GNU Toolchain and add its bin directory to PATH.' }
        $env:Path = "$($bundled.DirectoryName);$env:Path"
    }
    $roles = if ($Role -eq 'all') { @('host','recorder','ground') } else { @($Role) }
    foreach ($target in $roles) {
        $configuration=@('--preset',$target,"-DPython3_EXECUTABLE=$pythonExe")
        $buildArguments=@('--build','--preset',$target,'--parallel','6')
        if ($target -ne 'host') {
            $sourceId = & $Python -B Tools/firmware.py source-id
            if ($LASTEXITCODE -ne 0 -or $sourceId -isnot [string] -or $sourceId -cnotmatch '^[0-9a-f]{64}$') {
                throw "Could not fingerprint the firmware sources for $target."
            }
            # Restoring a source file can leave it older than its previous object.
            # Recompile the role before recording its source identity in a release.
            $buildArguments += '--clean-first'
        }
        & cmake @configuration
        if ($LASTEXITCODE) { throw "Configuration failed for $target" }
        & cmake @buildArguments
        if ($LASTEXITCODE) { throw "Build failed for $target" }
        if ($target -eq 'host') {
            & ctest --preset host
            if ($LASTEXITCODE) { throw 'Recorder host tests failed' }
        } else {
            $deploymentRole = if ($target -eq 'recorder') { 'flight' } else { 'ground' }
            & $Python Tools/firmware.py package --role $deploymentRole --build-dir "build/windows/$target" --output-dir "build/deploy/$deploymentRole" --expected-source $sourceId
            if ($LASTEXITCODE) { throw "Firmware validation/packaging failed for $target" }
        }
    }
} finally { Pop-Location }

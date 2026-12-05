param([Parameter(Mandatory=$true)] [string]$Python)

$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$tempRoot = [IO.DirectoryInfo]([IO.Path]::GetTempPath())
$scratch = $tempRoot.CreateSubdirectory("atlas-update-test-$([guid]::NewGuid())")
$checkout = Join-Path $scratch.FullName 'test checkout'
$flash = Join-Path $checkout 'Flash.ps1'
$programmer = Join-Path $scratch.FullName 'test programmer.ps1'
$log = Join-Path $scratch.FullName 'calls.jsonl'
$settings = Join-Path $scratch.FullName 'programmer.json'

function Assert-Rejected ([scriptblock]$Action, [string]$Expected) {
    $message = $null
    try { & $Action | Out-Null } catch { $message = $_.Exception.Message }
    if (!$message -or $message -notmatch $Expected) {
        throw "Expected a rejection matching '$Expected'. Received '$message'."
    }
}

function Get-Calls {
    if (Test-Path -LiteralPath $log) {
        Get-Content -LiteralPath $log | ForEach-Object { $_ | ConvertFrom-Json }
    }
}

try {
    $null = [IO.Directory]::CreateDirectory((Join-Path $checkout 'Tools'))
    Copy-Item -LiteralPath (Join-Path $repo 'Build.ps1'),(Join-Path $repo 'Flash.ps1') -Destination $checkout
    Copy-Item -LiteralPath (Join-Path $repo 'Tools/firmware.py') -Destination (Join-Path $checkout 'Tools')
    @'
from pathlib import Path
import sys
sys.path.insert(0, str(Path(sys.argv[1]) / "Tests"))
from test_firmware import fixture, fw
root = Path(sys.argv[2])
(root / "Core").mkdir()
(root / "CMakeLists.txt").write_text("project(test)\n")
(root / "Core/application.cmake").write_text("# test only\n")
stamp = fw.SOURCE_MARK + fw.source_fingerprint(root).encode() + b"\0"
for role, preset in (("flight", "recorder"), ("ground", "ground")):
    build = root / "build/windows" / preset
    build.mkdir(parents=True)
    fixture(build, role, extra=stamp)
work = root / "build"
fixture(work, "flight")
fw.package("flight", work, work / "legacy")
fixture(work, "ground", extra=stamp + b"another revision")
fw.package("ground", work, work / "alternate")
'@ | & $Python -B - $repo $checkout
    if ($LASTEXITCODE) { throw 'Could not prepare synthetic firmware packages.' }

    # Only the fixture's three-format samples exist here. The compiler and devices are simulated.
    $cmakeCalls = [Collections.Generic.List[object[]]]::new()
    $changeDuringBuild = $false
    function node { 'v20.0.0'; $global:LASTEXITCODE = 0 }
    function arm-none-eabi-gcc { throw 'The build fixture attempted to compile firmware.' }
    function cmake {
        $cmakeCalls.Add($args)
        if ($changeDuringBuild -and $args[0] -eq '--build') {
            [IO.File]::AppendAllText((Join-Path $checkout 'Core/application.cmake'), "# edit during build")
        }
        $global:LASTEXITCODE = 0
    }
    function ctest { $global:LASTEXITCODE = 0 }
    $buildScript = Join-Path $checkout 'Build.ps1'
    foreach ($entry in @(@('HOST','host'), @('FLIGHT','recorder'), @('GROUND','ground'))) {
        $cmakeCalls.Clear()
        & $buildScript -Role $entry[0] -Python $Python
        $configure, $compile = $cmakeCalls
        if ($cmakeCalls.Count -ne 2 -or $configure[1] -cne $entry[1] -or $compile[2] -cne $entry[1] -or
            !($configure -like '-DPython3_EXECUTABLE=*') -or
            (($compile -contains '--clean-first') -ne ($entry[1] -ne 'host'))) {
            throw "Unexpected build configuration for $($entry[0])."
        }
    }

    @'
$options = Get-Content -Raw -LiteralPath (Join-Path $PSScriptRoot 'programmer.json') | ConvertFrom-Json
$writeIndex = [Array]::IndexOf($args, '-w')
if ($writeIndex -lt 0) { throw 'Unexpected programmer invocation.' }
$passedImage = $args[$writeIndex + 1]
if ($options.replace) { [IO.File]::WriteAllText($options.replace, 'concurrent replacement') }
[pscustomobject]@{
    Image = $passedImage
    Hash = (Get-FileHash -LiteralPath $passedImage).Hash
    Arguments = $args
} | ConvertTo-Json -Compress | Add-Content -LiteralPath (Join-Path $PSScriptRoot 'calls.jsonl')
exit ([int]$options.code)
'@ | Set-Content -LiteralPath $programmer -Encoding utf8
    @{code=0} | ConvertTo-Json | Set-Content -LiteralPath $settings
    $base = @{Programmer=$programmer; Python=$Python}
    & $flash -List -WhatIf @base
    $reports = @{}
    foreach ($role in @('flight','ground')) {
        $report = & $flash -Role $role -Check -RequireCurrentSource @base
        $expected = (Get-FileHash -LiteralPath (Join-Path $report.Package $report.Image)).Hash
        if (@($report).Count -ne 1 -or $report.Role -cne $role -or $report.SourceStatus -cne 'Match' -or
            $report.HexSha256 -ne $expected -or $report.ImageSourceSha256 -cne $report.CheckoutSourceSha256) {
            throw "Invalid review for $role."
        }
        $reports[$role] = $report
        $elf = Join-Path $report.Package ([IO.Path]::ChangeExtension($report.Image, 'elf'))
        $attributes = [IO.File]::GetAttributes($elf)
        [IO.File]::SetAttributes($elf, $attributes -bor [IO.FileAttributes]::ReadOnly)
        try {
            & $flash -Role $role -Serial TESTONLY -ExpectedHexSha256 $expected -WhatIf @base
        } finally { [IO.File]::SetAttributes($elf, $attributes) }
    }
    $legacy = Join-Path $checkout 'build/legacy'
    if ((& $flash -Check -Role flight -Package $legacy @base).SourceStatus -cne 'Unrecorded') {
        throw 'An older package was labeled as current.'
    }
    $attempt = @{Role='ground'; Serial='TESTONLY'; Confirm=$false; Programmer=$programmer; Python=$Python}
    $mixed = Join-Path $checkout 'build/mixed'
    Copy-Item -LiteralPath $reports.ground.Package -Destination $mixed -Recurse
    Copy-Item -LiteralPath (Join-Path $reports.flight.Package 'manifest.json') -Destination $mixed -Force
    Assert-Rejected { & $flash @attempt -Package $mixed } 'review|role mismatch'
    Assert-Rejected { & $flash @attempt -ExpectedHexSha256 'abc' } 'ExpectedHexSha256'
    Assert-Rejected { & $flash @attempt -Package (Join-Path $checkout 'build/alternate') -ExpectedHexSha256 $reports.ground.HexSha256 } 'review|SHA-256'
    Assert-Rejected { & $flash -Role flight -Serial TESTONLY -Package $legacy -RequireCurrentSource -Confirm:$false @base } 'review|Unrecorded'
    $sourceFile = Join-Path $checkout 'Core/application.cmake'
    $previousSource = [IO.File]::ReadAllBytes($sourceFile)
    $changeDuringBuild = $true
    Assert-Rejected { & $buildScript -Role ground -Python $Python } 'packaging|changed during'
    $changed = & $flash -Check -Role ground @base
    if ($changed.SourceStatus -cne 'Changed' -or $changed.HexSha256 -ne $reports.ground.HexSha256) {
        throw 'A failed build replaced the last reviewed package or concealed the source edit.'
    }
    Assert-Rejected { & $flash @attempt -RequireCurrentSource } 'review|Changed'
    [IO.File]::WriteAllBytes($sourceFile, $previousSource)
    if (@(Get-Calls).Count -ne 0) { throw 'An offline or rejected operation invoked the programmer.' }

    foreach ($role in @('flight','ground')) {
        $report = $reports[$role]
        $transport = if ($role -eq 'flight') { 'swd' } else { 'dfu' }
        $port = if ($role -eq 'flight') { 'port=SWD' } else { 'port=USB2' }
        $settingsValue = @{code=0}
        if ($role -eq 'flight') { $settingsValue.replace = Join-Path $report.Package $report.Image }
        $settingsValue | ConvertTo-Json | Set-Content -LiteralPath $settings
        & $flash -Role $role -Transport $transport -DfuPort USB2 -Serial TESTONLY -RequireCurrentSource -ExpectedHexSha256 $report.HexSha256.ToUpperInvariant() -Confirm:$false @base
        $call = @(Get-Calls)[-1]
        if ($call.Hash -ne $report.HexSha256 -or $call.Arguments -notcontains $port -or
            $call.Arguments -notcontains 'sn=TESTONLY' -or $call.Arguments -notcontains '-v' -or
            [IO.Path]::GetFileName($call.Image) -cne $report.Image -or (Test-Path -LiteralPath $call.Image)) {
            throw "Incorrect file, verification request, interface, serial or cleanup for $role."
        }
    }
    Assert-Rejected { & $flash -Role flight -Serial TESTONLY -Confirm:$false @base } 'review|SHA-256'
    @{code=9} | ConvertTo-Json | Set-Content -LiteralPath $settings
    Assert-Rejected { & $flash @attempt -ExpectedHexSha256 $reports.ground.HexSha256 } 'Programming/verification failed \(programmer exit 9\)'
    $calls = @(Get-Calls)
    if ($calls.Count -ne 3 -or (Test-Path -LiteralPath $calls[-1].Image)) {
        throw 'An invalid package reached the programmer, a failure was retried, or a staged image survived.'
    }
    Write-Output 'Offline build, review, pinned handoff, failure handling and cleanup passed for both roles.'
} finally {
    if ($scratch.Parent.FullName.TrimEnd('\','/') -ne $tempRoot.FullName.TrimEnd('\','/') -or
        $scratch.Name -notlike 'atlas-update-test-*') { throw 'Unexpected test cleanup directory.' }
    $scratch.Delete($true)
}

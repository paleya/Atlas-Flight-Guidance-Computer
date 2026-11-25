param([Parameter(Mandatory=$true)] [string]$Python)

$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$scratch = [IO.Directory]::CreateDirectory((Join-Path ([IO.Path]::GetTempPath()) "atlas-upload-test-$([guid]::NewGuid())"))
$package = Join-Path $scratch.FullName 'package'
$programmer = Join-Path $scratch.FullName 'programmer.ps1'
$env:ATLAS_TEST_PROGRAMMER_LOG = Join-Path $scratch.FullName 'programmer.log'

try {
    @'
from pathlib import Path
import sys
sys.path.insert(0, str(Path(sys.argv[1]) / "Tests"))
from test_firmware import fixture, fw
build = Path(sys.argv[2])
fixture(build)
fw.package("flight", build, build / "package")
'@ | & $Python -B - $repo $scratch.FullName
    if ($LASTEXITCODE) { throw 'Could not create the offline upload fixture.' }

    $env:ATLAS_TEST_UPLOAD_SOURCE = Join-Path $package 'atlas-recorder.hex'
    $env:ATLAS_TEST_UPLOAD_HASH = (Get-FileHash -LiteralPath $env:ATLAS_TEST_UPLOAD_SOURCE).Hash
    @'
if ($args[0] -eq '-l') { throw 'A dry-run enumeration contacted the programmer.' }
$image = $args[([Array]::IndexOf($args, '-w') + 1)]
[IO.File]::WriteAllText($env:ATLAS_TEST_UPLOAD_SOURCE, 'concurrent replacement')
if ((Get-FileHash -LiteralPath $image).Hash -ne $env:ATLAS_TEST_UPLOAD_HASH) {
    throw 'The programmer received bytes other than those validated.'
}
[IO.File]::WriteAllText($env:ATLAS_TEST_PROGRAMMER_LOG, $image)
exit 0
'@ | Set-Content -LiteralPath $programmer -Encoding utf8

    $flash = Join-Path $repo 'Flash.ps1'
    & $flash -List -Programmer $programmer -WhatIf
    $readOnlyImage = Join-Path $package 'atlas-recorder.elf'
    $imageAttributes = [IO.File]::GetAttributes($readOnlyImage)
    [IO.File]::SetAttributes($readOnlyImage, $imageAttributes -bor [IO.FileAttributes]::ReadOnly)
    try {
        & $flash -Role FLIGHT -Serial TESTONLY -Package $package -Programmer $programmer -Python $Python -WhatIf
    } finally {
        [IO.File]::SetAttributes($readOnlyImage, $imageAttributes)
    }
    if (Test-Path -LiteralPath $env:ATLAS_TEST_PROGRAMMER_LOG) { throw 'A dry run performed an upload.' }
    & $flash -Role FLIGHT -Serial TESTONLY -Package $package -Programmer $programmer -Python $Python -Confirm:$false
    if (!(Test-Path -LiteralPath $env:ATLAS_TEST_PROGRAMMER_LOG)) { throw 'The mock programmer was not invoked.' }
    $uploaded = Get-Content -Raw -LiteralPath $env:ATLAS_TEST_PROGRAMMER_LOG
    if (Test-Path -LiteralPath $uploaded) { throw 'The staged image was not cleaned up after upload.' }

    $cmakeCalls = [Collections.Generic.List[object[]]]::new()
    function node { 'v20.0.0'; $global:LASTEXITCODE = 0 }
    function cmake { $cmakeCalls.Add($args); $global:LASTEXITCODE = 0 }
    function ctest { $global:LASTEXITCODE = 0 }
    & (Join-Path $repo 'Build.ps1') -Role HOST -Python $Python
    if ($cmakeCalls.Count -ne 2 -or $cmakeCalls[0][1] -cne 'host' -or $cmakeCalls[1][2] -cne 'host') {
        throw 'Build did not pass the canonical host role to CMake.'
    }
    Write-Output 'Dry runs, canonical roles, and verified image handoff passed with offline mocks.'
} finally {
    $scratch.Delete($true)
}

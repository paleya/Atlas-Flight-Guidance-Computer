<#
.SYNOPSIS
Review an Atlas firmware package or use the existing board programmer.
.DESCRIPTION
-Check returns one package review object without accessing a programmer.
-RequireCurrentSource checks the embedded build fingerprint against this checkout.
-ExpectedHexSha256 pins the exact HEX file for either a check or a programmer handoff.
.PARAMETER Role
Use flight for the recorder board or ground for the USB/radio bridge.
.PARAMETER Check
Return the role, target, file, digests, source status and package directory. Works offline.
.PARAMETER Package
Directory containing manifest.json and the role's ELF, BIN and HEX. Defaults to build/deploy/<role>.
.PARAMETER RequireCurrentSource
Stop unless the source fingerprint in the image matches the firmware sources beside this script.
.PARAMETER ExpectedHexSha256
Stop if the HEX differs from this previously recorded 64-character SHA-256 digest.
.PARAMETER Serial
Identifier of the selected interface. Both board roles use the same MCU model.
.PARAMETER List
Enumerate interfaces for the selected transport. -WhatIf previews enumeration offline.
.EXAMPLE
.\Flash.ps1 -Check -Role ground
.EXAMPLE
.\Flash.ps1 -Check -Role flight -RequireCurrentSource
#>
[CmdletBinding(SupportsShouldProcess=$true, DefaultParameterSetName='Program')]
param(
    [Parameter(Mandatory=$true, ParameterSetName='Program')]
    [Parameter(Mandatory=$true, ParameterSetName='Check')]
    [ValidateSet('flight','ground')] [string]$Role,
    [Parameter(Mandatory=$true, ParameterSetName='Check')] [switch]$Check,
    [Parameter(Mandatory=$true, ParameterSetName='Program')]
    [ValidatePattern('^[A-Za-z0-9]+$')] [string]$Serial,
    [Parameter(Mandatory=$true, ParameterSetName='List')] [switch]$List,
    [ValidateSet('swd','dfu')] [string]$Transport='swd',
    [ValidatePattern('^USB[0-9]+$')] [string]$DfuPort='USB1',
    [string]$Package,
    [Parameter(ParameterSetName='Program')]
    [Parameter(ParameterSetName='Check')]
    [ValidatePattern('\A[0-9a-fA-F]{64}\z')] [string]$ExpectedHexSha256,
    [Parameter(ParameterSetName='Program')]
    [Parameter(ParameterSetName='Check')] [switch]$RequireCurrentSource,
    [string]$Programmer,
    [string]$Python='python'
)
$ErrorActionPreference='Stop'
$checking = $PSCmdlet.ParameterSetName -eq 'Check'
if (!$checking -and !$Programmer) {
    $found=Get-Command STM32_Programmer_CLI -ErrorAction SilentlyContinue
    if ($found) { $Programmer=$found.Source }
    else { $Programmer=Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe' }
}
if ($PSCmdlet.ParameterSetName -eq 'List') {
    $interface=if ($Transport -eq 'swd') { 'stlink-only' } else { 'usb' }
    if ($List -and $PSCmdlet.ShouldProcess($interface, 'Enumerate programmer interfaces')) {
        & $Programmer -l $interface
        if ($LASTEXITCODE) { throw 'Programmer enumeration failed.' }
    }
    return
}
$Role = $Role.ToLowerInvariant()
if (!$Package) { $Package=Join-Path $PSScriptRoot "build/deploy/$Role" }
if (!(Test-Path -LiteralPath $Package -PathType Container)) {
    throw "The $Role package directory does not exist: $Package"
}
$source = (Resolve-Path -LiteralPath $Package).ProviderPath
$snapshot = [IO.Directory]::CreateDirectory((Join-Path ([IO.Path]::GetTempPath()) "atlas-upload-$([guid]::NewGuid())"))
try {
    $stem = if ($Role -eq 'flight') { 'atlas-recorder' } else { 'atlas-ground' }
    foreach ($name in @('manifest.json', "$stem.elf", "$stem.bin", "$stem.hex")) {
        $bytes = [IO.File]::ReadAllBytes((Join-Path $source $name))
        [IO.File]::WriteAllBytes((Join-Path $snapshot.FullName $name), $bytes)
    }

    # A concurrent rebuild can change the deployment directory while the
    # operator confirms. Validate and program the same isolated copies.
    $manifest = Join-Path $snapshot.FullName 'manifest.json'
    $reviewArguments = @('-B', (Join-Path $PSScriptRoot 'Tools/firmware.py'), 'review', $manifest,
                         '--role', $Role, '--source-root', $PSScriptRoot)
    if ($ExpectedHexSha256) { $reviewArguments += @('--expected-hex-sha256', $ExpectedHexSha256) }
    if ($RequireCurrentSource) { $reviewArguments += '--require-current' }
    $reviewJson = & $Python @reviewArguments
    if ($LASTEXITCODE) { throw 'Package review failed before device access.' }
    $review = $reviewJson | ConvertFrom-Json
    $review | Add-Member -NotePropertyName Package -NotePropertyValue $source
    if ($checking) {
        $review
        return
    }
    $image = Join-Path $snapshot.FullName "$stem.hex"
    if ($Transport -eq 'swd') {
        $arguments=@('-c','port=SWD',"sn=$Serial",'mode=UR','reset=HWrst','freq=1000','-w',$image,'-v')
    } else {
        $arguments=@('-c',"port=$DfuPort","sn=$Serial",'-w',$image,'-v')
    }
    Write-Host "Role $Role | target $($review.Target) | serial $Serial | source $($review.SourceStatus)"
    Write-Host "Reviewed HEX SHA-256 $($review.HexSha256)"
    Write-Host ('Programmer arguments: ' + (($arguments | ForEach-Object { '"' + $_ + '"' }) -join ' '))
    if ($PSCmdlet.ShouldProcess("$Transport serial $Serial", "Program and verify $Role firmware")) {
        & $Programmer @arguments
        if ($LASTEXITCODE) { throw "Programming/verification failed (programmer exit $LASTEXITCODE). Keep the output. The installed image is unconfirmed." }
        Write-Host "Programmer reported successful write verification for $Role on serial $Serial."
    }
} finally {
    try { $snapshot.Delete($true) }
    catch { Write-Warning "Temporary package cleanup failed at $($snapshot.FullName). $($_.Exception.Message)" }
}

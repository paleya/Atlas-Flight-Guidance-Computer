# The build step never programs hardware. -WhatIf validates the package only.
[CmdletBinding(SupportsShouldProcess=$true, DefaultParameterSetName='Program')]
param(
    [Parameter(Mandatory=$true, ParameterSetName='Program')]
    [ValidateSet('flight','ground')] [string]$Role,
    [Parameter(Mandatory=$true, ParameterSetName='Program')]
    [ValidatePattern('^[A-Za-z0-9]+$')] [string]$Serial,
    [Parameter(Mandatory=$true, ParameterSetName='List')] [switch]$List,
    [ValidateSet('swd','dfu')] [string]$Transport='swd',
    [ValidatePattern('^USB[0-9]+$')] [string]$DfuPort='USB1',
    [string]$Package,
    [string]$Programmer,
    [string]$Python='python'
)
$ErrorActionPreference='Stop'
if (!$Programmer) {
    $found=Get-Command STM32_Programmer_CLI -ErrorAction SilentlyContinue
    if ($found) { $Programmer=$found.Source }
    else { $Programmer=Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe' }
}
if ($List) {
    $interface=if ($Transport -eq 'swd') { 'stlink-only' } else { 'usb' }
    if ($PSCmdlet.ShouldProcess($interface, 'Enumerate programmer interfaces')) {
        & $Programmer -l $interface
        if ($LASTEXITCODE) { throw 'Programmer enumeration failed.' }
    }
    return
}
$Role = $Role.ToLowerInvariant()
if (!$Package) { $Package=Join-Path $PSScriptRoot "build/deploy/$Role" }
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
    & $Python (Join-Path $PSScriptRoot 'Tools/firmware.py') verify $manifest --role $Role
    if ($LASTEXITCODE) { throw 'Package validation failed. No device was contacted.' }
    $meta = Get-Content -Raw -LiteralPath $manifest | ConvertFrom-Json
    $image = Join-Path $snapshot.FullName "$stem.hex"
    if ($Transport -eq 'swd') {
        $arguments=@('-c','port=SWD',"sn=$Serial",'mode=UR','reset=HWrst','freq=1000','-w',$image,'-v')
    } else {
        $arguments=@('-c',"port=$DfuPort","sn=$Serial",'-w',$image,'-v')
    }
    Write-Host "Role: $Role | target: $($meta.target), $($meta.silicon) | serial: $Serial"
    Write-Host ('Programmer arguments: ' + (($arguments | ForEach-Object { '"' + $_ + '"' }) -join ' '))
    if ($PSCmdlet.ShouldProcess("$Transport serial $Serial", "Program and verify $Role firmware")) {
        & $Programmer @arguments
        if ($LASTEXITCODE) { throw 'Programming/verification failed. Preserve the programmer output; do not assume the image is usable.' }
        Write-Host 'Programmer completed successfully. Disconnect, power off, return BOOT0 LOW, then power on for the startup checks.'
    }
} finally {
    $snapshot.Delete($true)
}

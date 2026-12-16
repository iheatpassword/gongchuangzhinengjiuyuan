param([switch]$Json)

# Enumerate present Horco CMSIS-DAP v2 probes and map their USB serial number to
# the Windows COM port and USB location. Read-only: only reads registry/serial
# port names; it does not open either COM port or probe SWD.
$ErrorActionPreference = 'Stop'

$vidPid = 'VID_FAED&PID_4873'
$usbEnum = 'HKLM:\SYSTEM\CurrentControlSet\Enum\USB'
$activePorts = @([System.IO.Ports.SerialPort]::GetPortNames())
$composites = @{}

# Composite USB devices (parent) carry the probe's stable serial number and
# physical location. Windows creates them once per physical USB device.
foreach ($key in Get-ChildItem (Join-Path $usbEnum $vidPid) -ErrorAction SilentlyContinue) {
    $props = Get-ItemProperty $key.PSPath
    if ($props.ParentIdPrefix) {
        $composites[$props.ParentIdPrefix] = [pscustomobject]@{
            Serial   = $key.PSChildName
            Location = $props.LocationInformation
        }
    }
}

$probes = @()
$mi02 = Join-Path $usbEnum "$vidPid&MI_02"
foreach ($key in Get-ChildItem $mi02 -ErrorAction SilentlyContinue) {
    $props = Get-ItemProperty $key.PSPath
    $port = $null
    $params = Join-Path $key.PSPath 'Device Parameters'
    if (Test-Path $params) {
        $port = (Get-ItemProperty $params -ErrorAction SilentlyContinue).PortName
    }
    if (-not $port -and $props.FriendlyName -match '\((COM\d+)\)') {
        $port = $Matches[1]
    }
    if (-not $port -or $activePorts -notcontains $port) {
        continue
    }

    # Example MI_02 instance: 7&2156bb11&0&0002; its composite parent has
    # ParentIdPrefix 7&2156bb11&0. Strip the trailing 4-hex interface suffix.
    $prefix = $key.PSChildName -replace '&[0-9A-Fa-f]{4}$', ''
    $parent = $composites[$prefix]
    if (-not $parent) {
        continue
    }
    $probes += [pscustomobject]@{
        Port     = $port
        Serial   = $parent.Serial
        Location = $parent.Location
        Instance = "$vidPid&MI_02\$($key.PSChildName)"
    }
}

$probes = @($probes | Sort-Object { [int]($_.Port -replace '\D', '') })
if ($Json) {
    $probes | ConvertTo-Json -Depth 3
} elseif ($probes.Count -eq 0) {
    Write-Output 'No present Horco VID_FAED/PID_4873 serial-interface probes found.'
} else {
    $probes | Format-Table Port, Serial, Location, Instance -AutoSize
    Write-Output 'The USB serial number is the stable identity. COM number can change with USB topology; label cables by serial.'
}

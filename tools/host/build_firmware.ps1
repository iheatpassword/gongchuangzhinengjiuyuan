# Build Debug firmware and optionally flash with OpenOCD (HORCO CMSIS-DAP).
# Usage:
#   powershell -NoProfile -ExecutionPolicy Bypass -File tools\host\build_firmware.ps1
#   powershell -NoProfile -ExecutionPolicy Bypass -File tools\host\build_firmware.ps1 -Configure -Flash
#
# Why not just `cmake --build --preset Debug`?  That is the normal path and is
# documented in README.  In one sandboxed DSH session ninja.exe hung before
# spawning any compiler; running the same pending ninja commands through
# cmd.exe worked.  This script keeps the reproducible workaround available.
param([switch]$Flash, [switch]$Configure)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$bundle = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles'
function Find-BundleBin([string]$name) {
    $d = Get-ChildItem (Join-Path $bundle $name) -Directory | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $d) { throw "bundle not found: $name" }
    return (Join-Path $d.FullName 'bin')
}
$bins = @('gnu-tools-for-stm32', 'ninja') | ForEach-Object { Find-BundleBin $_ }
$env:PATH = ($bins -join ';') + ';' + $env:PATH

$buildDir = Join-Path $root 'build\Debug'
if ($Configure -or -not (Test-Path (Join-Path $buildDir 'build.ninja'))) {
    Push-Location $root
    try { & cmake --preset Debug; if ($LASTEXITCODE -ne 0) { throw 'cmake configure failed' } }
    finally { Pop-Location }
}

Push-Location $buildDir
try {
    $lines = & ninja -n -v 2>&1 | Where-Object { $_ -match '^\[\d+/\d+\]\s' }
    Write-Host "pending ninja steps: $($lines.Count)"
    foreach ($line in $lines) {
        $cmd = $line -replace '^\[\d+/\d+\]\s+', ''
        # cmake/ninja may write progress to stderr; Windows PowerShell 5 wraps
        # that as NativeCommandError under ErrorActionPreference=Stop, so lower
        # it just for this invocation and check the exit code explicitly.
        $oldEap = $ErrorActionPreference
        $ErrorActionPreference = 'Continue'
        $out = & cmd /c $cmd 2>&1 | ForEach-Object { "$_" }
        $buildExit = $LASTEXITCODE
        $ErrorActionPreference = $oldEap
        if ($buildExit -ne 0) {
            $out | Select-Object -Last 25 | ForEach-Object { Write-Host ("   " + $_) }
            throw "build step failed ($buildExit)"
        }
        $out | Select-String -Pattern 'warning:|error:|FLASH:|DTCMRAM:' | ForEach-Object { Write-Host ("   " + $_.Line.Trim()) }
    }
}
finally { Pop-Location }

if ($Flash) {
    $d = Get-ChildItem (Join-Path $bundle 'openocd-gdbserver') -Directory | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    $ocd = Join-Path $d.FullName 'bin\openocd.exe'
    $scr = Join-Path $d.FullName 'scripts'
    $elf = (Join-Path $buildDir 'H7a.elf') -replace '\\', '/'
    $log = Join-Path $root 'reports\last_flash.log'
    # adapter serial picks HORCO (faed:4873, 1b207a35); WCH (1a86:8012) is not SWD.
    # OpenOCD writes progress to stderr; Windows PowerShell treats that as a
    # terminating NativeCommandError when ErrorActionPreference is Stop.
    $oldEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    & $ocd -s $scr -f interface/cmsis-dap.cfg -c "adapter serial 1b207a35" -c "adapter speed 1000" `
        -f target/stm32h7x.cfg -c "program `"$elf`" verify reset exit" *> $log
    $flashExit = $LASTEXITCODE
    $ErrorActionPreference = $oldEap
    Select-String -Path $log -Pattern 'Verified OK|Programming Failed|Error' | Select-Object -Last 5 | ForEach-Object { $_.Line.Trim() }
    if ($flashExit -ne 0 -or -not (Select-String -Path $log -Pattern 'Verified OK' -Quiet)) { throw 'flash verify failed; see reports\last_flash.log' }
}
Write-Host 'firmware build script done.'

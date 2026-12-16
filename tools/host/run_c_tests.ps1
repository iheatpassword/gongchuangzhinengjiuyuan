# Build and run the pure-C host unit tests (N10 protocol + N10 safety core + heading outer loop).
# Requires MSVC (Visual Studio 2022/2026 Build Tools) on this Windows machine.
# Usage:  powershell -NoProfile -ExecutionPolicy Bypass -File tools\host\run_c_tests.ps1
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$out = Join-Path $root 'build\hosttests'
New-Item -ItemType Directory -Force -Path $out | Out-Null

$candidates = @(
    'C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat',
    'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat'
)
$vcvars = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $vcvars) { throw 'vcvars64.bat not found; install MSVC Build Tools or edit this script.' }

$suites = @(
    @{ Name = 'test_n10_protocol';    Src = 'Core\App\n10_lidar';      Sources = @('n10_protocol.c', 'tests\test_n10_protocol.c') },
    @{ Name = 'test_n10_safety';      Src = 'Core\App\n10_lidar';      Sources = @('n10_safety.c', 'n10_protocol.c', 'tests\test_n10_safety.c') },
    @{ Name = 'test_heading_control'; Src = 'Core\App\motor_control';  Sources = @('heading_control.c', 'tests\test_heading_control.c') }
)
$failed = 0
foreach ($suite in $suites) {
    $src = Join-Path $root $suite.Src
    $exe = Join-Path $out ($suite.Name + '.exe')
    $srcs = ($suite.Sources | ForEach-Object { '"' + (Join-Path $src $_) + '"' }) -join ' '
    $cmd = 'call "' + $vcvars + '" >nul && cl /nologo /utf-8 /W4 /WX /std:c11 /I"' + $src + '" /Fe:"' + $exe + '" /Fo:"' + $out + '\\" ' + $srcs
    & cmd /c $cmd
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path $exe)) {
        Write-Host ("BUILD FAILED: " + $suite.Name)
        $failed++
        continue
    }
    & $exe
    if ($LASTEXITCODE -ne 0) { $failed++ }
}
if ($failed -ne 0) { Write-Host "$failed C test suite(s) failed"; exit 1 }
Write-Host 'All C host test suites passed.'

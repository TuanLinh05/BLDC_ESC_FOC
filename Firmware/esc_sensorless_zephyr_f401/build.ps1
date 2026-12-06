<#
  Build & Verify ESC_BTL_01122026 Sensorless 6-Step Firmware v2.0 (STM32F401CCU6, Zephyr 3.7.0)

    powershell -ExecutionPolicy Bypass -File build.ps1            # incremental + host tests
    powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine  # clean rebuild + host tests
    powershell -ExecutionPolicy Bypass -File build.ps1 -KeepDebug # also copy .elf/.map/.bin to dist\

  All temporary staging & build outputs are routed to D:\Antigravity\<YYYY-MM-DD>\tmp\.
#>
param(
    [switch]$Pristine,
    [switch]$SkipHostTests,
    [switch]$KeepDebug
)
$ErrorActionPreference = "Stop"

function Default($value, $fallback) { if ($value) { $value } else { $fallback } }
function PickPath($envVal, $candidates) {
    if ($envVal) { return $envVal }
    foreach ($c in $candidates) { if (Test-Path $c) { return $c } }
    return $candidates[0]
}

$App     = $PSScriptRoot
$Today   = (Get-Date).ToString("yyyy-MM-dd")
$TmpRoot = "D:\Antigravity\$Today\tmp"
New-Item -ItemType Directory -Force -Path $TmpRoot | Out-Null
$env:TEMP = $TmpRoot
$env:TMP  = $TmpRoot

$env:ZEPHYR_BASE              = PickPath $env:ZEPHYR_BASE @("D:\zephyrproject\zephyr", "E:\zephyrproject\zephyr")
$env:ZEPHYR_SDK_INSTALL_DIR   = PickPath $env:ZEPHYR_SDK_INSTALL_DIR @("D:\zephyr-sdk\zephyr-sdk-0.16.8", "E:\zephyr-sdk\zephyr-sdk-0.16.8")
$env:ZEPHYR_TOOLCHAIN_VARIANT = "zephyr"
$env:PYTHONUTF8               = "1"
$Venv   = PickPath $env:ZEPHYR_VENV @("D:\zephyrproject\.venv", "E:\zephyrproject\.venv")
$Dtc    = Default $env:DTC_DIR "C:\msys64\mingw64\bin"
$Ucrt   = "C:\msys64\ucrt64\bin"
$env:PATH = "$Venv\Scripts;$Dtc;$Ucrt;" + $env:PATH
$Python = "$Venv\Scripts\python.exe"

# [1/4] Run C99 host TDD unit tests first (fail-fast gate)
if (-not $SkipHostTests) {
    Write-Host "[1/4] Running ESC Sensorless v2.0 C99 host TDD unit tests..."
    & $Python "$App\tests\run_host_tests.py"
    if ($LASTEXITCODE) { throw "ESC Sensorless host unit tests failed" }
} else {
    Write-Host "[1/4] Skipping host unit tests (-SkipHostTests)"
}

# [2/4] Cross-compile Zephyr RTOS 3.7.0 firmware for blackpill_f401cc
$BuildDir = "$TmpRoot\esc_sensorless_zephyr_build"
if ($Pristine -and (Test-Path $BuildDir)) {
    Remove-Item -Recurse -Force $BuildDir
}

Write-Host "[2/4] Building Zephyr 3.7.0 Sensorless v2.0 firmware for blackpill_f401cc..."
$BuildDirCmake = $BuildDir -replace '\\', '/'
$AppCmake      = $App      -replace '\\', '/'
$PythonCmake   = $Python   -replace '\\', '/'
if (-not (Test-Path "$BuildDir\build.ninja")) {
    & cmake -GNinja -B "$BuildDirCmake" -S "$AppCmake" -DBOARD=blackpill_f401cc `
        "-DPython3_EXECUTABLE=$PythonCmake" `
        "-DDTC_OVERLAY_FILE=$AppCmake/boards/blackpill_f401cc.overlay"
    if ($LASTEXITCODE) { throw "Zephyr CMake configure failed" }
}
& ninja -C "$BuildDir"
if ($LASTEXITCODE) { throw "Zephyr Ninja build failed" }

# [3/4] Stage verified outputs to dist\
Write-Host "[3/4] Staging verified Intel HEX to dist\..."
$ZepOut = "$BuildDir\zephyr"
$Dist   = "$App\dist"
New-Item -ItemType Directory -Force -Path $Dist | Out-Null
Copy-Item "$ZepOut\zephyr.hex" "$Dist\esc_sensorless_f401_zephyr.hex" -Force
if ($KeepDebug) {
    foreach ($ext in "bin", "elf", "map") {
        Copy-Item "$ZepOut\zephyr.$ext" "$Dist\esc_sensorless_f401_zephyr.$ext" -Force
    }
}

# [4/4] Static verification: Flash/RAM bounds, Cortex-M4 vector table (incl. TIM1_CC, TIM2, DMA2_S0, OTG_FS), HEX CRC
Write-Host "[4/4] Verifying Flash/RAM bounds, Cortex-M4 vector table, and Intel HEX checksums..."
$HexPath = "$Dist\esc_sensorless_f401_zephyr.hex"
$BinPath = "$ZepOut\zephyr.bin"
& $Python "$App\tests\verify_hex.py" "$BinPath" "$HexPath" "$Dist"
if ($LASTEXITCODE) { throw "HEX/ELF verification failed" }

# Clean temporary build tree so D:\Antigravity\<date>\tmp stays tidy
Remove-Item -Recurse -Force -ErrorAction SilentlyContinue $BuildDir

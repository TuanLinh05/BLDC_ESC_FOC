<#
  Flash ESC_BTL_01122026 Zephyr HEX to STM32F401CCU6 Black Pill via STM32CubeProgrammer CLI (ST-LINK).
#>
$ErrorActionPreference = "Stop"
$Hex = Join-Path $PSScriptRoot "dist\esc_bringup_f401_zephyr.hex"
if (-not (Test-Path $Hex)) {
    throw "HEX not found at $Hex — run build.ps1 first."
}
$Cli = @(
    "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    "C:\Program Files (x86)\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
) | Where-Object { Test-Path $_ } | Select-Object -First 1

if (-not $Cli) {
    Write-Host "STM32_Programmer_CLI.exe not found; open STM32CubeProgrammer GUI and flash:"
    Write-Host "  $Hex"
    exit 1
}

& $Cli -c port=SWD mode=UR -w "$Hex" -v -rst
if ($LASTEXITCODE) { throw "Flash failed with exit code $LASTEXITCODE" }
Write-Host "FLASH OK -> $Hex"

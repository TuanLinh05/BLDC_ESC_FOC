# BLDC ESC FOC — STM32F401CCU6 (Zephyr RTOS)

Dự án thiết kế và điều khiển **ESC 3 pha cho động cơ BLDC (A2212 1000KV)** sử dụng vi điều khiển **STM32F401CCU6 (WeAct Black Pill)** chạy **Zephyr RTOS 3.7.0**, hỗ trợ từ giai đoạn bring-up phần cứng, điều khiển **Sensorless 6-Step BEMF** đến **Field-Oriented Control (FOC)** (Ortega Flux Observer & cảm biến góc từ **MT6701**).

## Cấu trúc thư mục

| Thư mục | Mô tả |
|---|---|
| `Hardware/` | Thiết kế mạch Altium Designer gồm board chính `ESC_BTL_01122026` và mạch `DriverFET_04122026` (schematic, PCB, PDF, script auto-layout). |
| `Firmware/` | 3 bộ firmware Zephyr RTOS 3.7.0 cho STM32F401CCU6:<br>• `esc_bringup_zephyr_f401`: kiểm thử phần cứng theo từng giai đoạn<br>• `esc_sensorless_zephyr_f401`: điều khiển Sensorless 6-Step BEMF (v2.5.0)<br>• `esc_foc_zephyr_f401`: điều khiển FOC 16 kHz SVPWM + Flux Observer / MT6701 / Position Control (v3.9.0) |
| `Tools/` | Phần mềm điều khiển & giám sát trên PC:<br>• `esc_debug_gui/`: Debug GUI (PyQt6 + `pyqtgraph`) + Mock ESC Simulator<br>• `esc_gui/`: BLDC ESC Studio demo GUI (PyQt6, Auto Calib, FFT)<br>• `esc_gui_avalonia/`: BLDC ESC Studio (.NET 10 Avalonia UI + xUnit headless tests) |
| `3D_Print/ESC_A2212_MT6701_Stand/` | Bộ gá thử nghiệm in 3D (CadQuery, STL, STEP, 3MF cho Bambu Lab A1) đỡ board ESC, động cơ A2212, cảm biến MT6701 và bộ kim/thước đo góc 360°. |
| `Data/` | Dữ liệu đo thực nghiệm trên mạch thật (Sensorless 6-Step và FOC) cùng script phân tích/đồ thị. |

## Phần cứng chính (`ESC_BTL_01122026`)

- **MCU:** STM32F401CCU6 (WeAct Black Pill, 256 KB Flash, 64 KB SRAM)
- **Tầng công suất & Gate Driver:** `3x TC4428A` + MOSFET `IRF4905` / `IRF3205` (`TIM1` `PA8/9/10`, `PB13/14/15`)
- **Đo dòng & điện áp:** `4x INA240A1` (3 dòng pha + dòng bus) và cầu phân áp `ADC1` (`PA0..PA7`)
- **Cảm biến vị trí / BEMF:** Bộ so sánh ZCD `LM339` (`PB1/PB8/PB9`) và header `I2C1` (`PB6/PB7`) cho encoder từ **MT6701**
- **Giao tiếp PC:** USB Type-C CDC ACM (`PA11/PA12`)

## Sử dụng nhanh

### 1. Build & nạp Firmware (Zephyr 3.7.0)

```powershell
# Ví dụ với firmware FOC (tương tự cho esc_bringup_zephyr_f401 và esc_sensorless_zephyr_f401)
cd Firmware\esc_foc_zephyr_f401
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug
powershell -ExecutionPolicy Bypass -File flash.ps1
```

### 2. Chạy Debug GUI & kiểm thử

```powershell
cd Tools\esc_debug_gui
python run_gui.py

# Chạy unit/integration tests
$env:QT_QPA_PLATFORM = "offscreen"
$env:PYTHONPATH = "$PWD"
pytest -v tests
```

## Tài liệu chi tiết trong repo

- [Firmware Bring-Up](Firmware/esc_bringup_zephyr_f401/README.md)
- [Firmware Sensorless 6-Step](Firmware/esc_sensorless_zephyr_f401/README.md)
- [Firmware FOC](Firmware/esc_foc_zephyr_f401/README.md)
- [Debug GUI (PyQt6)](Tools/esc_debug_gui/README.md)
- [ESC Studio Demo GUI (PyQt6)](Tools/esc_gui/README.md)
- [ESC Studio GUI (Avalonia .NET 10)](Tools/esc_gui_avalonia/README.md)
- [Hướng dẫn in 3D & lắp ráp](3D_Print/ESC_A2212_MT6701_Stand/HUONG_DAN_IN_VA_LAP.md)

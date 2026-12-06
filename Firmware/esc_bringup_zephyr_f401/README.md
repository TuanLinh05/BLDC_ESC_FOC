# ESC_BTL_01122026 Bring-Up Firmware (STM32F401CCU6 — Zephyr RTOS 3.7.0)

Firmware kiểm thử từng chức năng cho mạch ESC 3 pha `ESC_BTL_01122026`, giao tiếp **duy nhất qua USB Type-C CDC ACM (`PA11/PA12`)**, **tắt toàn bộ UART vật lý (`usart1`, `usart2`, `usart6`)**, chưa bật `I2C1`/MT6701.

## Kiến trúc 3 tầng
- `core/` (`esc_types.h`, `esc_sensors_math.c`, `esc_safety.c`, `esc_protocol.c`): C99 thuần độc lập phần cứng, chạy TDD unit test trực tiếp trên PC.
- `drivers/` (`hw_esc_power.c`, `hw_esc_sensors.c`, `usb_link.c`): Điều khiển STM32F401 (LL `TIM1` + `BDTR` dead-time + GPIO `BSRR`, Zephyr `ADC1` 8 kênh + `VREFINT`, `LM339` ZCD `PB1/PB8/PB9`, USB CDC ACM).
- `app/` (`esc_app.c`) & `src/main.c`: 3 luồng Zephyr RTOS (`esc_ctrl` 200 Hz + `IWDG`, `usb_rx` + cắt `STOP` tức thời, `telem_led` 20 Hz + LED `PC13`).

## Lệnh Build, Test & Nạp mạch

```powershell
# 1. Chạy toàn bộ Host C99 TDD unit tests + Build Zephyr 3.7.0 + Kiểm tra HEX/Vector Table
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug

# 2. Nạp file dist\esc_bringup_f401_zephyr.hex qua ST-LINK (SWD)
powershell -ExecutionPolicy Bypass -File flash.ps1
```

> **Lưu ý an toàn nguồn 5V:** Kiểm tra board WeAct Black Pill là bản **v3.0+ (có diode chắn dòng trên đường USB 5V)** trước khi cắm đồng thời cáp USB-C và nguồn `12V_MBUS`. Không nhấn nút `KEY` (`PA0`) khi đang đo dòng pha U (`I_U`).

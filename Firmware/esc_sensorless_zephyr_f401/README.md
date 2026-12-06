# ESC_BTL_01122026 — Sensorless 6-Step BEMF Firmware v2.0 (STM32F401CCU6, Zephyr 3.7.0)

Firmware v2.0 nâng cấp toàn diện cho mạch **ESC_BTL_01122026** (STM32F401CCU6 WeAct Black Pill, USB-C CDC ACM, tắt toàn bộ UART vật lý), tinh chỉnh mặc định cho động cơ **A2212 1000KV (12N14P, 7 cặp cực)**, giữ nguyên 100% tương thích ngược với các lệnh Bring-Up GĐ 1–4.

## Kiến trúc nâng cấp v2.0
- **`TIM1` (20 kHz, BDTR Dead-Time 1000 ns) + `CH4` ISR (prio 1):** Băm xung high-side siêu âm không rít tai, lấy mẫu bộ so sánh `LM339` ZCD (`PB1/PB8/PB9`) ngay trong cửa sổ PWM-ON (`~75%` xung ON) để loại bỏ hoàn toàn nhiễu đóng cắt.
- **`TIM2` (32-bit @ 1 MHz = 1 µs/tick, prio 1):** Đồng hồ micro-giây và ngắt `CC1` chuyển mạch 6-Step chính xác đến từng micro-giây (`ALIGN → RAMP → CLOSED_LOOP`), tự động khử nhiễu flyback (`blanking 20%`), bù trễ bộ lọc ZCD (`(N - 0.5) × 50 µs`), và trễ `30° - advance_deg` trước khi chuyển mạch.
- **`ADC1` + `DMA2_Stream0` (9-rank circular scan: `PA0..PA7` + `IN17 VREFINT`):** Kích đồng bộ từ `TIM1_CC4` ở 2 kHz trong cửa sổ PWM-ON giúp xóa nhiễu aliasing dòng điện và tạo nền sẵn sàng cho FOC sau này.
- **Bảo vệ 2 tầng OCP & Stall:** Ngắn mạch cứng (`≥ max(2.5×I_max, 20 A)`) ngắt tức thì trong 1 mẫu; quá dòng liên tục (`> I_max`, mặc định `10000 mA`) lọc 3 tick (15 ms); tự cắt 6 FET nếu mất khóa ZCD/kẹt trục (`ESC_FAULT_STALL`).
- **2 chế độ điều khiển mượt:** Ga trực tiếp (`SL_START,<duty_pm>,<dir>`) với **Lean V/f Duty Ramp** (`Align 7.5%`, `Ramp 9% → 14.1%` theo RPM) kết hợp **Phase-Pull Handover** (tự kéo pha stator về góc mô-men tối ưu `90°` cho động cơ không tải để chốt cạnh ZCD thực và vào `CLOSED_LOOP` tức thì, tốc độ tăng ga `slew 25%/s`) và Ổn tốc vòng kín Speed PI (`SL_RPM,<rpm>,<dir>`), chuyển chế độ không giật (`bumpless transfer`).

## Biên dịch & Nạp
```powershell
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug
powershell -ExecutionPolicy Bypass -File flash.ps1
```
Output Intel HEX: `dist\esc_sensorless_f401_zephyr.hex`.

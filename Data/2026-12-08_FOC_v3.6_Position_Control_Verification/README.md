# Báo cáo Kiểm chứng Nâng cấp FOC v3.6.2 — Vòng Điều khiển Vị trí Đa vòng Đã Hiệu chuẩn trên Phần cứng Thật (MT6701 14-bit)

- **Ngày thực hiện:** 2026-12-08
- **Phiên bản Firmware:** `3.6.2-foc-f401` (nâng cấp liên hoàn từ `3.5.0` → `3.6.0` → `3.6.1` → `3.6.2`)
- **Nền tảng phần cứng:** `ESC_BTL_01122026` (STM32F401CCU6 BlackPill, Zephyr RTOS 3.7.0, TIM1 16 kHz Center-Aligned SVPWM 1202 ns dead-time, HW ADC1-DMA2_Stream0, MT6701 14-bit I2C1 `400 kHz` trên Header `J1`: `PB6=SCL, PB7=SDA`)
- **Trạng thái dữ liệu (Epistemic Transparency):**
  - **Đã nghiệm thu & đo trực tiếp trên phần cứng thật (`COM23`, 2026-12-08, `V_bus = 12.17–12.27 V`, xem Mục 2 và `raw/real_com23_v361_verified.json`):**
    - Độ tuyến tính nam châm MT6701 qua 360°: **`-0.63° .. +0.80°` cơ** (`0 LSB` nhiễu tĩnh); `FOC_ALIGN` chốt `enc_zero = 184.526°`, `enc_dir = -1`.
    - Qua oscilloscope nội bộ `FOC_CAP` `2 kHz`, phát hiện `v3.6.1` mặc định (`kp_vel = 7.0 × spd_kp = 0.0161 A/RPM`) tự kích `89.8 Hz` (`±5.1 A`) do trễ tổng hợp MT6701 + polling thực tế (`~1266 Hz` + trễ nội bộ cảm biến `~2.4 ms`).
    - Khi hạ hệ số giảm chấn tương đương `kp_vel = 0.00483 A/RPM`, `ki_hold = 0.675 A/(deg·s)`, `pos_kp = 6.0`, **17/17 bước góc trên mạch thật** (gồm 5 góc liên tiếp `0°..4°` quét trọn chu kỳ cogging, 9 góc đa vòng đến `+1080° / -360°`, và đảo chiều nhanh 6 vòng `2500 RPM`) khóa cứng hoàn toàn trong **`0.087° .. 0.374°`**, gợn dòng giữ tĩnh trên oscilloscope giảm **22×** xuống **`[-166 .. +281] mA`**, `V_bus_peak = 12.271 V`, `fault = 0x00`.
    - Bản **`v3.6.2-foc-f401`** đóng gói chính xác các hệ số đã chứng minh trên mạch thật (`kp_vel = 2.1 × spd_kp`, `ki_hold = 7.5 × spd_kp × pos_ki`, `pos_kp = 6.0` mặc định) vào mã nguồn firmware trong khi vẫn giữ nguyên `spd_kp = 2000 µA/RPM` cho vòng tốc độ `CLOSED_RPM` sắc nét (kể cả sau `FOC_NVM_RESET`).
  - **Dữ liệu `TC1` – `TC5` trong `verification_summary.json` và `plots/` là mô phỏng C99 SIL** chạy trực tiếp mã nguồn sản xuất `v3.6.2-foc-f401` (`-std=c99 -O2 -Wall -Wextra -Werror`) trên mô hình động cơ PMSM A2212 đã hiệu chuẩn từ dữ liệu đo thật ngày `2026-12-07` và `2026-12-08`.

---

## 1. Tóm tắt Nâng cấp Kiến trúc `v3.5.0` → `v3.6.0` → `v3.6.1` → `v3.6.2`

| Hạng mục | `v3.5.0` | `v3.6.0` / `v3.6.1` | `v3.6.2` (Bản hoàn thiện hiệu chuẩn từ `COM23`) |
|---|---|---|---|
| **Tần số lấy mẫu MT6701 I2C1** | `1 kHz`, Elec-PLL ZOH | `v3.6.0`: `1 kHz` Mech-PLL (`220 rad/s`) · `v3.6.1`: `2 kHz` (`320 rad/s`) | **`2 kHz` (`500 µs`)** (`CONFIG_SYS_CLOCK_TICKS_PER_SEC=2000`), Mech-PLL **`320 rad/s`** + ngoại suy `16 kHz` (giữ Safety & Speed PI `200 Hz = 5 ms`) |
| **Vòng vị trí (`ESC_FOC_CLOSED_POS = 10`)** | Chưa có | `v3.6.0`: `200 Hz` · `v3.6.1`: `16 kHz` (`kp_vel = 7.0·spd_kp`, quá gắt với trễ MT6701 thật → `89.8 Hz` buzz) | **`16 kHz` (`62.5 µs`)** với hệ số đã hiệu chuẩn từ `FOC_CAP` thật: **`kp_vel = 2.1·spd_kp·(1+kd)` (`0.00483 A/RPM`)**, **`ki_hold = 7.5·spd_kp·pos_ki` (`0.675 A/(deg·s)`)**, **`pos_kp = 6.0` mặc định**, lò xo chống cogging `±1.5 A`, tích phân giữ tải dwell-timer `≥ 35 ms` không khe chết, giữ `spd_kp = 2000 µA/RPM` cho `CLOSED_RPM` |
| **Băng thông vòng dòng (`curr_bw_hz`)** | `200 Hz` | `v3.6.1`: `350 Hz` | **`350 Hz`** mặc định |
| **Tài nguyên Flash / RAM (STM32F401CCU6)** | `116,612 B` / `~54.7 KB` | `120,916 B` / `121,164 B` | **`121,148 B / 131,072 B`** Flash (`92.43%`, dư `9.92 KB`), **`54,912 B / 65,536 B`** RAM (`83.79%`, dư `10.62 KB`) |

---

## 2. Kết quả Nghiệm thu Thực tế trên Phần cứng Thật (`COM23`, 2026-12-08)

Dữ liệu đo trực tiếp trên board `ESC_BTL_01122026` + A2212 không tải + MT6701 lưu tại `raw/real_com23_v361_verified.json` (dùng đúng tổ hợp hệ số `kp_vel = 0.00483 A/RPM`, `ki_hold = 0.675 A/(deg·s)`, `pos_kp = 6.0` đã đóng gói thành mặc định của `v3.6.2`):

| Bài đo thực tế trên `COM23` | Kết quả đo được | Đánh giá |
|---|---|---|
| **Quét 5 góc liên tiếp `0°, +1°, +2°, +3°, +4°`** (phủ trọn chu kỳ cogging) | Sai số max **`0.087° .. 0.220°`**, `p2p = 0.022° .. 0.198°`, ổn định **`62–78 ms`** (giữ ngược đỉnh `+3°` ở `I_q = +316 mA` vẫn đứng im `0.098°`; ở `+4°` `p2p = 0.022°` = 1 LSB) | **PASS** |
| **Quét đa vòng (`+15°, +45°, +90°, +180°, +360°, +720°, +1080°, -360°, 0°`)** | Mọi góc `max|e| = 0.108° .. 0.374°`, `p2p ≤ 0.308°`; riêng `+180°..+1080°` đều về đích trong **`0.02°–0.07°`** | **PASS** |
| **Oscilloscope `FOC_CAP` `2 kHz` lúc giữ tĩnh (512 mẫu)** | `rpm = [-18 .. +18]`, **`I_q = [-166 .. +281] mA`** (giảm **22×** so với `±5.1 A` ở `89.8 Hz` trước hiệu chuẩn) | **PASS** |
| **Đảo chiều nhanh 6 vòng (`+1080° → -1080° → 0°` @ `2500 RPM`)** | Đích `+1079.87°`, `-1080.02°`, `-0.18°` (`max|e| ≤ 0.22°`), đỉnh **`V_bus = 12.271 V`** (chỉ tăng `+21 mV`) | **PASS** |
| **Vòng tốc độ MT6701 (`CLOSED_RPM`)** | `60 → 59.2 RPM`, `300 → 297.9 RPM`, `1000 → 1000.6 RPM` (`[980..1018]`) | **PASS** |
| **Hiệu năng CPU & An toàn (`FOC_PERF`)** | ISR trung bình **`28.7 µs`**, tối đa **`34.9 µs / 62.5 µs`**, **`0` overrun**, `15,963 Hz` DMA, **`fault = 0x00`** | **PASS** |

---

## 3. Kết quả Kiểm chứng C99 SIL `v3.6.2-foc-f401` (`TC1` – `TC5`)

Toàn bộ **5/5 bộ C99 unit tests** (`test_esc_foc_ctrl`: `17/17` suite gồm test hồi quy độ trễ MT6701 thật `test_v362_mt6701_real_latency_90hz_stability`) và **20/20 Python/GUI/cross-language C99 pytests** đều **PASS**.

| Test Case | Kịch bản kiểm chứng (C99 SIL) | Chỉ số chính (`v3.6.2`) | Đánh giá |
|---|---|---|---|
| **TC1** | A/B ngoại suy MT6701 `2 kHz → 16 kHz` (`4000 RPM`, `7 PP`, `enc_dir=-1`, trễ `60 µs`) | `v3.5` ZOH Max = **`49.770°`** vs `v3.6.2` RMS = **`0.078°`**, Max = **`0.101°`** | **PASS** |
| **TC2** | Đáp ứng bước đa vòng `+10° / +90° / +360° / +1080° / -540°` | Sai số tĩnh **`0.008° .. 0.016°`** (`< 1 LSB` mọi bước), ổn định `±0.5°` trong `66–427 ms` | **PASS** |
| **TC3** | Kháng nhiễu mô-men tải tĩnh ngoài tại `0 RPM` (`0 → 12 mN·m`, `~1.26 A`) | Lệch đỉnh **`9.96°`**, tự kéo về **`0.290°`**, dòng giữ **`I_q = 1.325 A`** (`I_d ≈ 0 A`) | **PASS** |
| **TC4** | Đảo chiều 6 vòng (`+1080° → -1080°` @ `3000 RPM`) + rút nóng MT6701 | Đỉnh **`V_bus = 12.106 V`**, sai số đích **`0.0132°`**, cắt nghịch lưu trong **`62.5 µs`** | **PASS** |
| **TC5** | Chuông A2212 không tải (`J = 2.2 µkg·m²`) + cogging `12N14P ±3.8 mN·m` | Đỉnh bất ổn định: sai số **`0.101°`** (**`0.000°` p2p**!); đáy ổn định: **`0.0017°`**; hạ `pos_kp = 5.0`: **`1.333°`** (không kẹt khe chết) | **PASS** |

---

## 4. Biểu đồ Kiểm chứng C99 SIL (180 DPI)

### TC1 — So sánh A/B Bộ ngoại suy MT6701 `2 kHz → 16 kHz`
![TC1 Extrapolator A/B](plots/01_mt6701_1khz_extrapolator_ab.png)

### TC2 — Đáp ứng bước Vị trí Đa vòng (`10° / 90° / 360° / +1080° / -540°`)
![TC2 Position Step Responses](plots/02_position_step_responses.png)

### TC3 — Kháng nhiễu Mô-men Giữ tĩnh tại `0 RPM` (`12 mN·m`)
![TC3 Holding Torque Disturbance](plots/03_holding_torque_disturbance.png)

### TC4 — Đảo chiều 6 Vòng (Bus-Pumping OVP) & Cắt An toàn khi Mất kết nối MT6701 (`62.5 µs`)
![TC4 Reversal OVP and Fault](plots/04_multiturn_reversal_ovp_and_fault.png)

### TC5 (`v3.6.2`) — Ổn định hóa Đỉnh Cogging Bất ổn định `12N14P` trên Chuông Không tải (`J = 2.2 µkg·m²`)
![TC5 12N14P Cogging Crest Stabilization](plots/05_12n14p_cogging_crest_v361.png)

---

## 5. Hướng dẫn Nạp Firmware `v3.6.2-foc-f401`

1. Nạp file Intel HEX đã kiểm chứng bằng STM32CubeProgrammer:
   `D:\HK261\DTCSUD\BTL_02\Firmware\esc_foc_zephyr_f401\dist\esc_foc_f401_zephyr.hex`
2. Lưu ý NVM Sector 5 nếu vừa nâng từ `v3.6.1` đã lưu `spd_kp = 600`:
   - Vì `v3.6.2` đã đóng gói sẵn hệ số giảm chấn `2.1×` và `pos_kp = 6.0`, hãy trả `spd_kp` về mặc định chuẩn **`FOC_PI,2000,12000`** rồi gửi **`FOC_SAVE`** (khi `IDLE`) — giữ nguyên hiệu chuẩn `FOC_ALIGN` đã lưu, đồng thời cho cả vòng vị trí lẫn vòng tốc độ `CLOSED_RPM` chạy ở thông số tối ưu.
   - Nếu muốn đặt lại sạch toàn bộ từ đầu: gửi `FOC_NVM_RESET` → `CAL_ZERO` → `FOC_ALIGN` → `FOC_SAVE`.

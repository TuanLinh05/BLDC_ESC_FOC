# Bộ Dữ Liệu Thực Đo & Tinh Chỉnh A2212 1000KV — ESC_BTL_01122026 (v2.4.0-sensorless-f401)

- **Ngày thu thập:** `2026-12-06` (`22:56 – 23:08`, GMT+7)
- **Phần cứng:** Mạch 3 pha `ESC_BTL_01122026` (`STM32F401CCU6` Black Pill, 6 MOSFET `IRF4905` / `IRF3205`, driver `TC4428A`, 4× `INA240A1DR` `2 mΩ / 40 mV/A`, 3× `LM339DR` ZCD với cầu chia `10 kΩ / 2.4 kΩ / 10 nF`)
- **Động cơ:** BLDC A2212 vàng `1000KV` (`12N14P`, `7` cặp cực, chạy **không tải / đã tháo cánh quạt**)
- **Nguồn cấp:** Adapter `12 V` không có mạch hạn dòng (`V_bus` không tải đo được `11.991 ± 0.011 V`)
- **Firmware:** `2.4.0-sensorless-f401` (Zephyr RTOS 3.7.0, USB-C CDC ACM trên `COM23`, `TIM1` 20 kHz + `TIM2` 1 µs)
- **Tần số ghi dữ liệu:** `50 Hz` (`STREAM,20`, đồng bộ khung `TEL` và `SL`), giám sát an toàn 2 tầng trên host (`max_duty = 40.0%`, `V_min = 9.5 V`, `I_max = 10 A`)

---

## 1. Cấu trúc thư mục dữ liệu

```
2026-12-06_A2212_1000KV_Sensorless_v2.4/
├── README.md                              # Báo cáo tổng hợp, mô hình toán học & khuyến nghị thuật toán
├── analysis_summary.json                  # Các hệ số khớp mô hình & chỉ số so sánh PI
├── 01_idle_info_cal_zero/                 # Kiểm tra INFO, CAL_ZERO (1634–1639 mV) & nhiễu nền 50 Hz
│   ├── tel.csv, sl.csv, summary.json
├── 02_startup_and_duty_staircase_cw/      # Khởi động CW + bậc thang Duty 9%–24% (lên & xuống) + coast-down
│   ├── tel.csv, sl.csv, summary.json
├── 02b_high_rpm_limit_probe_26pct/        # Thăm dò trần tốc độ 26% (~6400 RPM) ở Advance=5° (đạt ngưỡng Nyquist 20 kHz)
│   ├── tel.csv, sl.csv, summary.json
├── 03_sensorless_tuning_sweep/            # Quét tham số SL_CFG: advance (0–15°), blanking (10–20%), zcd_filter (1–2)
│   ├── tel.csv, sl.csv, summary.json
├── 03b_advance_fine_and_high_rpm/         # Quét mịn advance (8°, 10°, 12°, 14°) & kiểm tra tải cao 24%–28%
│   ├── tel.csv, sl.csv, summary.json
├── 04_ccw_verification_and_symmetry/      # Xác minh chiều ngược CCW (12%–22%) & đối xứng CW/CCW
│   ├── tel.csv, sl.csv, summary.json
├── 05_duty_step_sysid/                    # Đáp ứng bậc thang Duty vòng hở 50 Hz (10%–20%) phục vụ SysID
│   ├── tel.csv, sl.csv, summary.json
├── 06_speed_pi_tuning/                    # So sánh trực tiếp 3 bộ thông số Speed PI (2000–4200 RPM)
│   ├── 01_baseline_kp25_ki80_adv05_{tel,sl}.csv
│   ├── 02_imc_kp28_ki145_adv10_{tel,sl}.csv
│   ├── 03_imc_fast_kp38_ki200_adv10_{tel,sl}.csv
│   └── summary.json
├── plots/                                 # 4 đồ thị kỹ thuật độ phân giải cao (180 DPI)
│   ├── 01_duty_rpm_current_cw_ccw.png
│   ├── 02_advance_angle_zcd_tuning.png
│   ├── 03_step_sysid_model_fit.png
│   └── 04_speed_pi_comparison.png
└── scripts/                               # Mã nguồn Python tự động thu thập & phân tích (tái lập 100%)
    ├── esc_daq.py
    ├── exp01_idle_cal.py
    ├── exp02_duty_staircase_cw.py
    ├── exp03_04_05_suite.py
    ├── exp03_05_rerun.py
    ├── exp06_speed_pi_and_adv_fine.py
    └── analyze_and_plot.py
```

---

## 2. Định dạng cột CSV

- **`tel.csv` (50 Hz):** `host_t_s, mcu_t_ms, phase, mode, fault_hex, fet_hex, zcd_hex, vdda_mv, raw_iu, raw_iv, raw_iw, raw_itot, raw_u12v, raw_uu, raw_uv, raw_uw, iu_ma, iv_ma, iw_ma, itot_ma, vbus_mv, vu_mv, vv_mv, vw_mv`
- **`sl.csv` (50 Hz):** `host_t_s, mcu_t_ms, phase, state, step_idx, dir, duty_pm, t_step_us, erpm, rpm, target_rpm, zcd_locks, zcd_misses, pi_mode`
  - `state`: `0 = IDLE`, `1 = ALIGN`, `2 = RAMP`, `3 = CLOSED_LOOP`
  - `duty_pm`: đơn vị phần nghìn (`160` = `16.0%`)

---

## 3. Mô hình nhận dạng thực đo của hệ A2212 + ESC_BTL_01122026

### 3.1. Đặc tính nền cảm biến (`Exp 01`)
- `V_bus` không tải: **`11,991 ± 11.2 mV`**, `V_DDA = 3,271 mV`
- Hiệu chuẩn 0 A (`CAL_ZERO`): **`[1634, 1636, 1636, 1639] mV`** (lệch < 3 mV so với `VDDA/2 = 1635.5 mV`)
- Độ lệch chuẩn nhiễu nền dòng điện: `I_U = 48.0 mA`, `I_V = 37.0 mA`, `I_W = 48.2 mA`, `I_Total = 64.8 mA`

### 3.2. Đặc tính tĩnh Duty → RPM & đối xứng CW / CCW (`Exp 02` & `Exp 04`)
Trên dải hoạt động không tải ổn định **`9.0% – 24.0%` (`1,691 – 5,815 RPM`)**, động cơ vận hành ở chế độ dòng gián đoạn (DCM) với quan hệ gần như tuyến tính tuyệt đối:

$$\text{RPM}(D_{\text{‰}}) = 27.341 \cdot D_{\text{‰}} - 703.7 \qquad (R^2 = 0.99782)$$

- Hệ số khuếch đại tĩnh: **$K_{\text{dc}} = 27.34\,\text{RPM/‰}$** (`273.4 RPM / 1% duty`)
- Ngưỡng cắt vùng chết: **$D_0 = 25.7\text{‰}$** (`2.57%`)
- Độ đối xứng thuận/ngược cực tốt (sai lệch `< 1.8%`):
  - `12.0%`: CW `2,561 RPM` vs CCW `2,571 RPM` (`+0.39%`)
  - `16.0%`: CW `3,704 RPM` vs CCW `3,729 RPM` (`+0.67%`)
  - `18.0%`: CW `4,253 RPM` vs CCW `4,329 RPM` (`+1.79%`)
  - `22.0%`: CW `5,185 RPM` vs CCW `5,211 RPM` (`+0.49%`)

### 3.3. Mô hình động lực học bậc 1 từ đáp ứng bậc thang (`Exp 05`)
Khớp trực tiếp hàm truyền bậc 1 theo đầu vào `duty_pm(t)` thực (đã bao gồm giới hạn tốc độ tăng ga `slew = 200 ‰/s`):

$$G(s) = \frac{\Delta\text{RPM}(s)}{\Delta D_{\text{‰}}(s)} = \frac{27.34}{0.196\,s + 1}$$

- **Mô hình đối xứng:** $\tau = \mathbf{196\,\text{ms}}$ (`RMSE = 139.1 RPM`, tiệm cận ngưỡng nhiễu đo tốc độ ~120 RPM)
- **Mô hình bất đối xứng (phản ánh đúng vật lý băm High-Side PWM):**
  - Tăng tốc (chủ động cấp điện): **$\tau_{\text{up}} = 160\,\text{ms}$**
  - Giảm tốc (hãm ma sát quán tính): **$\tau_{\text{dn}} = 230\,\text{ms}$** (`RMSE = 131.1 RPM`)

---

## 4. Kết quả tinh chỉnh tham số Sensorless & Speed PI (`Exp 03`, `03b`, `06`)

### 4.1. Bộ thông số tối ưu khuyến nghị cho A2212 1000KV trên mạch `ESC_BTL_01122026`

| Tham số | Giá trị cũ (v2.4 mặc định) | **Giá trị tối ưu thực nghiệm** | Lợi ích đã kiểm chứng trên mạch thật |
|---|---:|---:|---|
| `ramp_start_us` | `18000 µs` | **`13000 µs`** | Khởi động `0.70–0.75 s`, **loại bỏ hoàn toàn** ngắt giả `OCP_TOTAL` ở bước 2 |
| `ramp_duty_pm` | `90 ‰` | **`85 ‰`** | Giảm dòng khởi động ban đầu, chạy êm hơn |
| `advance_deg` | `5°` | **`10°`** | Bù đúng trễ pha RC `10 nF` + `LM339` + tự cảm; **chuỗi ZCD Lock tăng 20× (`8 → 214–507`)**, giảm ~6–7% duty cần thiết ở cùng RPM |
| `blanking_pct` / `zcd_filter` | `10%` / `2` | **`10%` / `2`** | Ổn định nhất trong dải `1,700–5,800 RPM` |
| `SL_PI`: `Kp` / `Ki` | `25` / `80` | **`28` / `145`** | Thiết kế theo IMC ($\lambda = 0.25\,\text{s}$), giảm thời gian lên **1.77×** (`0.535 s → 0.302 s`), sai số xác lập giảm **4×** (`22.1 → 5.6 RPM`) |

Lệnh áp dụng nhanh qua USB Console (hoặc GUI Tab 5):
- `SL_CFG,7,75,250,85,13000,1400,10,2,10`
- `SL_PI,28,145`

### 4.2. Bảng so sánh 3 bộ điều khiển tốc độ vòng kín Speed PI (`Exp 06`, dải `2000–4200 RPM`)

| Cấu hình | Thời gian khởi động | Rise time 10→90% TB | Sai số xác lập TB (raw / lọc) | ZCD Lock max | Tỷ lệ ZCD Miss @ 2600–3200 RPM | Ghi chú |
|---|---:|---:|---:|---:|---:|---|
| `Baseline (Kp=25, Ki=80, Adv=5°)` | `0.750 s` | `0.535 s` | `22.1 / 30.9 RPM` | `33` | `13.3 – 18.6%` | Đáp ứng chậm, tốn thêm ~0.7% duty |
| **`IMC Tối ưu (Kp=28, Ki=145, Adv=10°)`** | **`0.703 s`** | **`0.302 s`** | **`5.6 / 17.1 RPM`** | **`507`** | **`0.0%`** | **Cân bằng tốt nhất: nhanh, êm, ít vọt lố** |
| `IMC Nhanh (Kp=38, Ki=200, Adv=10°)` | `0.719 s` | `0.271 s` | `17.9 / 24.6 RPM` | `738` | `0.0%` | Vọt lố & dao động duty cao hơn (`d_std ~2.3‰`) |

---

## 5. Các phát hiện phần cứng & định hướng phát triển thuật toán tiếp theo (v2.5 / v3.0 / FOC)

Dữ liệu thực đo đã chỉ ra **3 hiện tượng phần cứng/firmware rất rõ ràng** làm cơ sở thiết kế thế hệ thuật toán tiếp theo:

1. **Xung nhiễu chuyển mạch âm trên nhánh pha `V` (`HI_V` / `Q3` / `U5`) ở tốc độ khởi động chậm (`step 2`, `step 3`):**
   - Trong `02_startup_and_duty_staircase_cw` và `03/05` (lần chạy `ramp_start = 18 ms`), cứ đúng bước `step 2 (V+ W-)` hoặc `step 3 (V+ U-)` ở duty thấp `9%`, `I_V`, `I_W`, và `I_Total` đồng loạt tụt âm xuống `-7` tới `-11 A` (`V_bus` nháy nhẹ `11.95 → 11.1 V`), trong khi tổng Kirchhoff lệch hẳn `0` (`-17 A`).
   - **Khuyến nghị phần cứng:** Kiểm tra hàn/chân tụ bypass `C9/C10`, diode tắt nhanh `D3/D4`, trở gate `R11/R14` của `U5 (TC4428A)` pha `V` và đường nối mass `R35 (0 Ω)` giữa `MGND–GND`.
   - **Khuyến nghị phần mềm (v2.5):** Đặt mặc định `ramp_start_us = 13000 µs` (đã xác minh vượt qua êm 100%) và/hoặc bỏ qua 1 chu kỳ lấy mẫu ADC ngay sau khi `TIM2` vừa chuyển mạch pha.

2. **Điểm lấy mẫu `ADC1` Rank-4 (`I_Total`) chạm đúng cạnh tắt PWM ở vùng `Duty = 20% – 24%`:**
   - Do `TIM1_CC4` kích ở `50%` `t_ON` (`5.5 µs` ở `22%` duty) và `PA3 (I_Total)` đứng ở Rank 4 (`+5.7 µs` sau Rank 1 = `11.2 µs` ≈ `t_ON = 11.0 µs`), giá trị `I_Total` bị nhảy vọt giả lên `4.2 – 4.7 A` ở đúng vùng `21–24%` rồi tự tụt lại `1.7 A` ở `26%` (`t_ON = 13 µs`, vượt hẳn qua cạnh tắt!).
   - **Khuyến nghị cho thuật toán dòng / FOC:** Đưa `I_Total` lên trước hoặc giảm thời gian lấy mẫu `PA0..PA3` về `15 cycles` (chỉ mất `1.28 µs/kênh`, tổng 4 kênh dòng = `5.1 µs`), hoặc kích `ADC1` bằng phần cứng `TIM1_TRGO` sớm hơn ở `25–30%` `t_ON` để cả 4 kênh dòng nằm trọn trong cửa sổ `PWM-ON`.

3. **Trần tốc độ của phương pháp polling ZCD 20 kHz (`~6,200 – 6,400 RPM`):**
   - Với `Advance = 12°`, động cơ chạy ổn định tới `26%` (`6,235 RPM`, `t_step = 229 µs`) và chạm ngưỡng mất đồng bộ ở `28%` (`> 6,700 RPM`, `t_step < 210 µs`) vì lấy mẫu polling `50 µs` chỉ còn `≤ 4` mẫu mỗi bước 60°.
   - **Khuyến nghị cho v3.0 / Sensorless tốc độ cao / Observer:**
     - Chuyển bắt sườn `ZCD_U/V/W` (`PB1/PB8/PB9`) sang **ngắt cạnh ngoài `EXTI` + chốt dấu thời gian `TIM2->CNT` độ phân giải `1 µs`** (kèm lọc blanking phần mềm theo thời gian thực), cho phép mở rộng trần tốc độ lên `10,000+ RPM` và giảm nhiễu đo tốc độ từ `±130 RPM` xuống `< ±25 RPM`.
     - Hoặc triển khai **bộ ước lượng tốc độ Kalman / Alpha-Beta + góc đánh lửa sớm thích nghi theo tốc độ** (`advance_deg(RPM)` tăng tuyến tính từ `6° @ 1500 RPM` lên `14° @ 6000 RPM`) dựa trên chính tập dữ liệu 50 Hz này.

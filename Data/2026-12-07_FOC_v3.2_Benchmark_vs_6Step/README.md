# Báo Cáo Thực Đo, Tinh Chỉnh & So Sánh Định Lượng: Sensorless 6-Step (`v2.4/v2.5`) vs Sensorless FOC (`v3.2.0`)

- **Ngày thu thập:** `2026-12-07` (`01:34 – 01:39`, GMT+7)
- **Phần cứng:** Mạch 3 pha `ESC_BTL_01122026` (`STM32F401CCU6` Black Pill, đã hoàn thiện dây câu `MGND` + tụ lọc cục bộ Pha W, 6 MOSFET `IRF4905`/`IRF3205`, driver `TC4428A`, 4× `INA240A1DR` `2 mΩ / 40 mV/A`)
- **Động cơ:** BLDC A2212 vàng `1000KV` (`12N14P`, `7` cặp cực, **không tải / tháo cánh quạt**, không có encoder MT6701)
- **Nguồn cấp:** Adapter `12 V` không hạn dòng (`V_bus` không tải `12,010.5 ± 6.6 mV`)
- **Firmware đối chiếu:**
  - **Sensorless 6-Step BEMF:** `v2.4.0-sensorless-f401` (`20 kHz` TIM1 + `1 µs` TIM2, bộ dữ liệu `2026-12-06_A2212_1000KV_Sensorless_v2.4`)
  - **Sensorless FOC (Ortega Flux Observer):** `v3.2.0-foc-f401` (`16.000 kHz` Center-Aligned SVPWM, `1202 ns` dead-time, mô hình trừ `V_dt` riêng cho Observer)

---

## 1. Cấu trúc thư mục dữ liệu

```
2026-12-07_FOC_v3.2_Benchmark_vs_6Step/
├── README.md                                  # Báo cáo tổng hợp & bảng so sánh định lượng
├── comparison_summary.json                    # Chỉ số tổng hợp JSON (6-Step vs FOC)
├── 01_idle_info_cal_ident/                    # INFO, CAL_ZERO, nền nhiễu 50 Hz, FOC_IDENT (Rs & obs_dt_frac @ 1200 ns)
├── 02_rpm_staircase_cw/                       # Bậc thang CW 1500 → 6000 → 2000 RPM (mặc định v3.2: ψf=1200 µWb)
├── 03_min_and_max_rpm_envelope/               # Thăm dò trần tốc độ cao tới 8500 RPM (ψf=854 µWb)
├── 04_ccw_symmetry/                           # Kiểm chứng đối xứng chiều ngược CCW (2000 → 5000 RPM)
├── 05_speed_pi_tuning_vs_6step/               # So sánh 1-1 trên đúng biên dạng 6-step (2200→3200→4200→2600→3600→2000 RPM)
│   ├── 01_v32_default_f1200_kp2000_ki12000_{tel,foc}.csv
│   ├── 02_flux854_kp2000_ki12000_{tel,foc}.csv
│   ├── 03_flux854_kp3500_ki24000_fast_{tel,foc}.csv
│   ├── 04_flux854_kp1400_ki9000_smooth_{tel,foc}.csv
│   └── summary.json
├── 06_cw_staircase_tuned_flux854/             # Bậc thang CW 1500 → 6000 RPM sau hiệu chuẩn ψf=854 µWb
├── 07_low_rpm_floor_flux854/                  # Thăm dò ngưỡng tốc độ thấp nhất giữ khóa 100% (2000 → 550 RPM)
├── plots/                                     # 5 đồ thị kỹ thuật 180 DPI phục vụ báo cáo
│   ├── 01_speed_envelope_and_jitter_vs_6step.png
│   ├── 02_power_and_dq_mtpa_comparison.png
│   ├── 03_speed_pi_6step_vs_foc_overlay.png
│   ├── 04_speed_pi_metrics_matrix.png
│   └── 05_rpm_ripple_and_low_rpm_floor.png
└── scripts/                                   # Mã nguồn Python tự động đo & vẽ đồ thị (tái lập 100%)
```

---

## 2. Kết quả nhận dạng thông số mạch & động cơ (`Exp 01`, `03B`, `06`)

1. **Nhiễu nền cảm biến (`Exp 01`):**
   - `V_bus = 12,010.5 ± 6.6 mV`, `V_DDA = 3,274 mV`, `CAL_ZERO = [1636, 1636, 1636, 1641] mV`
   - Độ lệch chuẩn nhiễu dòng nền giảm còn **`26.5 – 32.5 mA`** (cải thiện rõ so với `37 – 48 mA` trước khi sửa vòng `MGND` Pha W).
2. **`FOC_IDENT` 2 điểm ở dead-time `1200 ns @ 16 kHz`:**
   - `I_d = 854.2 mA → V_d = 420.2 mV`; `I_d = 1909.1 mA → V_d = 518.0 mV`
   - **Sụt áp dead-time biến tần:** **`V_dt = 341.0 mV`** (giảm `2.4×` so với `816.1 mV` ở `3000 ns`) → **`obs_dt_frac = 0.0213`** (khớp `3%` với giá trị mặc định `0.0220` trong `v3.2.0`!).
   - **Điện trở pha vi phân:** `R_s = 92.7 mΩ` (ở dòng thấp `0.85–1.9 A`, tổng trở nóng thực tế `~105–124 mΩ`).
3. **Từ thông nam châm vĩnh cửu thực đo (`|V_dq|` vs `ω_e` qua dải `2000 – 8500 RPM`):**
   - Khớp tuyến tính đạt giao điểm gần 0 (`V_0 = 22.5 mV`): **`ψ_f = 895.1 µWb`** (`KV_LL,peak ≈ 880 RPM/V`, `KV_LL,rms ≈ 1244 RPM/V`).
   - Khi hạ thông số `ψ_f` trong `FOC_CFG` từ `1200 µWb → 854 µWb` (gần sát giá trị thật `~895 µWb`), độ rung tốc độ giảm **`3.5×`**, sai số MAE giảm **`3.5×`**, và dòng tiêu thụ giảm **`~9%`**!

---

## 3. Bảng so sánh định lượng trực tiếp: **6-Step BEMF (`v2.4`) vs Sensorless FOC (`v3.2.0`)**

### 3.1. Tổng quan dải vận hành & chất lượng điều khiển
| Chỉ tiêu đo trực tiếp trên phần cứng | Sensorless 6-Step BEMF (`v2.4`) | FOC `v3.2` Mặc định (`ψf=1200`) | **FOC `v3.2` Tinh chỉnh (`ψf=854`)** | Mức cải thiện (FOC tinh chỉnh vs 6-Step) |
|---|---:|---:|---:|---:|
| **Tốc độ thấp nhất giữ khóa 100%** | `1,691 RPM` (`duty 9%`) | `~1,500 RPM` | **`738.8 RPM`** (`750 RPM` đặt, `100%` lock) | **Thấp hơn `2.3×`** |
| **Tốc độ cao nhất ổn định (12 V)** | `~6,400 RPM` (trần Nyquist ZCD) | `6,000 RPM` (đo tới) | **`8,501.4 ± 8.7 RPM`** (`0.10%` rung!) | **Cao hơn `+33%`** (chưa chạm trần SVPWM) |
| **Tỷ số dải tốc độ (`max / min`)** | `3.8 : 1` | `~4.0 : 1` | **`11.5 : 1`** | **Rộng hơn `3.0×`** |
| **Độ rung tốc độ xác lập tại `~4000 RPM`** | `128 – 230 RPM` (`3.5–5.4%`) | `63.9 RPM` | **`19.0 – 21.1 RPM`** (`0.5%`) | **Êm hơn `6× – 11×`** |
| **Độ rung tốc độ xác lập tại `~6000 RPM`** | `251.2 RPM` (`5815 RPM`) | `27.1 RPM` | **`8.5 RPM`** (`0.14%`) | **Êm hơn `~30×`** |
| **Đối xứng CW / CCW (`3000–5000 RPM`)** | Sai lệch `0.4 – 1.8%` | *(không đo riêng)* | **Sai lệch `0.003 – 0.02%`** (`4000.0` vs `-3999.3`) | Bám chính xác cả 2 chiều |
| **Sai số xác lập Speed PI (`MAE`, 6 bậc)** | `17.1 RPM` (tối ưu IMC) | `6.4 RPM` | **`1.8 RPM`** | **Chính xác hơn `9.5×`** |
| **Độ rung TB Speed PI (`avg σ_RPM`)** | `141.5 RPM` (IMC) / `112.3` (Base) | `93.5 RPM` | **`26.1 – 26.5 RPM`** | **Êm hơn `5.3×`** |
| **Thời gian đáp ứng bậc `10–90%` (`Rise`)** | `0.302 s` (IMC) / `0.271 s` (Fast) | `0.034 s` | **`0.010 – 0.028 s`** | **Nhanh hơn `10× – 27×`** |

### 3.2. Ma trận tinh chỉnh Speed PI trên đúng biên dạng 6 bậc (`2200 → 3200 → 4200 → 2600 → 3600 → 2000 RPM`)
| Cấu hình điều khiển | `MAE` (RPM) | `avg σ_RPM` (RPM) | `Rise 10–90%` (s) | Vọt lố lớn nhất (RPM) | `V_bus` đỉnh khi hãm (mV) | Ghi chú |
|---|---:|---:|---:|---:|---:|---|
| 6-Step Baseline (`Kp=25, Ki=80, adv=5°`) | `30.9` | `112.3` | `0.535` | `327` | `~12,050` | Không phanh chủ động |
| 6-Step IMC tối ưu (`Kp=28, Ki=145, adv=10°`) | `17.1` | `141.5` | `0.302` | `~320` | `~12,050` | Tốt nhất nhóm 6-Step |
| 6-Step Fast (`Kp=38, Ki=200, adv=10°`) | `24.6` | `140.8` | `0.271` | `~360` | `~12,050` | Nhanh nhất nhóm 6-Step |
| FOC `v3.2` mặc định (`ψf=1200, 2.0/12`) | `6.4` | `93.5` | `0.034` | `623` | `13,092` | `ψf` hơi cao so với thực tế |
| **FOC `ψf=854` Cân bằng (`Kp=2000, Ki=12000`)** | **`1.8`** | **`26.5`** | **`0.028`** | `557` | `13,113` | **Đề xuất cân bằng tốt nhất** |
| **FOC `ψf=854` Nhanh (`Kp=3500, Ki=24000`)** | **`1.8`** | `29.0` | **`0.010`** | **`393`** | `13,444` | Đáp ứng cực nhanh, vọt lố nhỏ nhất |
| **FOC `ψf=854` Êm nguồn (`Kp=1400, Ki=9000`)** | `2.4` | **`26.1`** | `0.031` | `697` | **`12,850`** | An toàn nhất cho adapter 12V khi hãm |

---

## 4. Lưu ý khoa học & Các phát hiện kỹ thuật quan trọng từ dữ liệu thực đo
1. **Minh bạch về so sánh dòng nguồn `I_Total` giữa 2 đợt đo:**
   - Bộ dữ liệu 6-Step (`2026-12-06`) được đo **trước** khi câu dây `MGND` + tụ lọc Pha W. Ở vùng góc sớm tối ưu (`adv = 8–14°`, `~3800–4050 RPM`), 6-step ăn `206 – 327 mA` (khi không bị nhiễu bắn thông); nhưng từ `> 4500 RPM`, 6-step bị tăng dòng mạnh lên `3.8 – 4.2 A` do cả lỗi bắn thông Pha W lẫn trượt ZCD (`25–32%` miss). Trong khi đó FOC `v3.2` sau sửa phần cứng chạy ổn định `184 mA @ 1500 RPM`, `405 mA @ 4000 RPM`, `534 mA @ 6000 RPM`, và chỉ **`613 mA (7.33 W)` tại `8501 RPM`**.
2. **Hiện tượng bơm áp ngược lên adapter 12V khi giảm tốc đột ngột (Regenerative Bus-Pumping):**
   - Khác với 6-step thả trôi, FOC đồng bộ 2 chiều phanh rất gắt (`~30 ms`) nên năng lượng cơ hồi tiếp về tụ bus đẩy `V_bus` lên `12.85 – 13.44 V` ở bước giảm `1600 RPM` (`4200 → 2600`), và lên tới `13.76 V` (rồi kích bảo vệ hiccup của adapter sụt ngắn xuống `9.99 V`) khi giảm đột ngột `2000 RPM` (`-5000 → -3000`).
   - **Gợi ý nâng cấp trực tiếp cho `v3.3`:** Thêm **Bộ giới hạn gia tốc tốc độ đặt (Ramp/S-curve)** + **Bus-Pumping OVP Limiter** (tự bóp `I_q` hãm khi `V_bus > 12.8 V`).
3. **Bù trễ pha số `1.5 · ω_e · T_s` ở tốc độ rất cao (`> 4000 RPM`):**
   - Tại `6000 RPM` (`ω_e = 4398 rad/s`), trễ điều khiển `1.5` chu kỳ PWM (`94 µs`) tương đương góc trễ `~24°`, kết hợp với sai lệch nền switching `±10 mV` (`±250–350 mA`) của `INA240` khiến trục `I_q` đo được bị lệch âm nhẹ ở tốc độ cao dù công suất thực vẫn dương (`+6.4 W`). Bổ sung bù góc `θ_inv = θ_e + 1.5 · ω_e · T_s` và cập nhật mặc định `ψ_f = 895 µWb` (thay cho `1200 µWb`) trong phiên bản tiếp theo sẽ giúp tối ưu MTPA (`I_d ≈ 0`, `I_q > 0`) trên toàn dải tốc độ.

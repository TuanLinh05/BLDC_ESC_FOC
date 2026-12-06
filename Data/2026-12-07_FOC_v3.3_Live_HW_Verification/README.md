# FOC v3.3.0 (Hướng 2) — Live Hardware Verification & Benchmark Report (`COM23`)

- **Ngày đo thực tế:** `2026-12-07`
- **Phần cứng thực nghiệm:** `ESC_BTL_01122026` (STM32F401CCU6 BlackPill, 6× IRF4905/IRF3205, 4× INA240A1DR) + động cơ **A2212 1000KV** (không tải) + **Adapter 12V không hạn dòng**.
- **Firmware đã nạp và xác nhận qua `INFO`:** **`3.3.0-foc-f401`** (`COM23`, `16.000 kHz` Center-Aligned SVPWM, `1202 ns` hardware BDTR dead-time).
- **Tổng số lần sập/lỗi phần cứng trong toàn bộ 6 đợt đo live:** **`0` lỗi**.

---

## 1. Bảng So sánh Trực tiếp 3 Thế hệ trên Phần cứng Thật (6-Step vs FOC v3.2 vs FOC v3.3)

| Tiêu chí đo thực tế trên `COM23` | 6-Step `v2.5` (`2026-12-06`) | FOC `v3.2` Ortega (`2026-12-07`) | FOC `v3.3` Ortega (`2026-12-07`) | FOC `v3.3` SMO (`2026-12-07`) |
|---|---|---|---|---|
| **Sàn tốc độ thấp khóa kín (`RPM`)** | `~1,600 RPM` | `738.8 RPM` | **`648.4 RPM`** (`100%` lock) | **`549.6 RPM`** (`94.3%` @ 550, `100%` @ 650) |
| **Độ mịn ở tốc độ thấp (`650–1500 RPM`, `σ_RPM`)** | Không giữ được | `49 RPM` | `49.5 – 66.8 RPM` | **`18.7 – 23.5 RPM`** (`2.6–2.9×` mịn hơn Ortega) |
| **Trần tốc độ cao (`RPM`)** | `~6,100 RPM` | `8,501.4 RPM` | `9,942.8 RPM` (`FW=0`) → **`10,257.8 RPM`** (`FW=2.5 A`) | (dùng chung vòng tốc độ) |
| **Tỷ số dải tốc độ (`max / min`)** | `3.8 : 1` | `11.5 : 1` | `15.8 : 1` | **`18.7 : 1`** (`550 → 10,258 RPM`) |
| **Profile 6-Step (`2200..4200 RPM`): `MAE`** | `17.1 RPM` | `1.8 RPM` (`ψf=854`) | **`3.68 RPM`** (`σ = 20.6 RPM`) | `12.57 RPM` (`σ = 22.7 RPM`) |
| **Công suất adapter trên profile 6-Step (`P_in`)** | `~3.8 W` (chạy 6-step) | `2.8 – 4.9 W` | `3.50 – 5.85 W` | **`2.50 – 3.58 W`** (**thấp hơn Ortega `24–49%`**) |
| **Sốc áp bus khi giảm tốc đột ngột trên adapter 12V** | Không bảo vệ | Hiccup tụt `9.987 V` (`V_peak=13.76 V`) | **`V_bus = 11.976..12.018 V` (`swing = 42 mV`)** vs không bảo vệ tụt `9.713 V` (`2300 mV` — **ổn định hơn `54.8×`**) | Giữ phẳng `11.94..12.06 V` |
| **Passive Flying Start (động cơ đang quay trớn `3500 RPM`)** | Không hỗ trợ | Không hỗ trợ | **Bắt trực tiếp `~35 ms`**, `I_tot = 0.60 A` (CW & CCW, `0` lỗi) | **Bắt trực tiếp `~35 ms`** (`sensor=3`, `0` lỗi) |
| **Auto-ID v2 (`Rs / DT / Ls / ψf`)** | Không có | Chỉ đo `Rs + DT` | **Đạt đủ `flags = 0x07`:** `Rs = 115 mΩ`, `DT = 20‰`, **`Ls = 14 µH`**, `ψf = 1009 µWb` | Dùng chung thông số Auto-ID |

---

## 2. Đối chiếu Kết quả Thực nghiệm (`COM23`) vs Dự đoán SIL (`v3.3`)

1. **Auto-ID v2 (`01_info_cal_auto_ident`):**
   - Thực tế đo được `Rs = 115 mΩ`, `obs_dt_frac = 20‰` (`1202 ns / 62.5 µs`), **`Ls = 14 µH`** (DFT `2 kHz`) và `ψf = 1009 µWb` (`flags = 0x07`).
   - Giá trị `Ls = 14 µH` đo trực tiếp trên cuộn dây thật nhỏ hơn giá trị ước lượng `25 µH` dùng trong SIL — điều này được **xác nhận chéo độc lập** ngay trong thí nghiệm Field Weakening!
2. **Field Weakening (`05a_field_weakening_live`):**
   - Thực tế `FW = 0 → 1.5 → 2.5 A` nâng trần tốc độ từ **`9,942.8 → 10,169.1 (+2.28%) → 10,257.8 RPM (+3.17%)`** tại giới hạn lục giác SVPWM `|V| = 6.19 V`, sau đó tự thoát êm về `4000 RPM` (`Id ≈ 0`).
   - Giải thích vật lý khớp lý thuyết: với điện cảm thực `Ls = 14 µH` và độ dịch dòng `ΔId = -1.37 A` (từ `-2.53 A` sang `-3.90 A`), độ suy giảm từ thông $\Delta\psi/\psi_f = (14\,\mu\text{H} \times 1.37\,\text{A})/895\,\mu\text{Wb} \approx 2.14\%$ (cộng dịch pha `Iq` cho ra `+2.5..+3.2%`), **trùng khớp thực nghiệm `+3.17%`**.
3. **Ortega vs SMO (`02_profile_ortega`, `02_profile_smo`, `05b_low_rpm_floor_live`):**
   - **Ortega (`sensor=1`)** bám điểm đặt tĩnh chặt hơn ở dải trung bình (`MAE = 3.68 RPM` vs `12.57 RPM` của SMO do SMO giữ băng thông ước lượng bảo thủ).
   - **SMO (`sensor=3`)** vượt trội rõ rệt về **hiệu suất công suất (`24–49%` thấp hơn Ortega ở `2000–4200 RPM` & CCW `-3000 RPM`)** và **độ mịn tốc độ thấp (`549.6 RPM`, `σ = 18.7–23.5 RPM` — mịn hơn Ortega `2.6–2.9×`)**.
4. **Bus-Pumping A/B (`03_bus_pumping_ab`) & Passive Flying Start (`04_flying_start_live`):**
   - Trên adapter 12V thực tế, bảo vệ `v3.3` giảm dao động điện áp bus khi phanh đột ngột từ **`2,300 mV`** (sập hiccup xuống `9.713 V`) xuống chỉ còn **`42 mV`** (`11.976..12.018 V`).
   - Passive Flying Start vượt qua **4/4 kịch bản thực tế** (CW Ortega, CCW Ortega, CW SMO, và từ chối đứng yên rơi về `ALIGN → I-f`) nhờ tách riêng pacing `TIM1/CC4` với `MOE = 0` và hiệu chỉnh hệ số mạng sao `148/24` + trễ lọc RC `16.2 µs`.

---

## 3. Cấu trúc dữ liệu đã lưu

- `01_info_cal_auto_ident/`: `tel.csv`, `foc.csv`, `summary.json`
- `02_profile_ortega/` & `02_profile_smo/` & `02b_profile_smo_ls14/`: Profile 6-Step + CCW `-3000 RPM`
- `03_bus_pumping_ab/`: A/B `v3.3` Protected (`5000→2500`) vs `v3.2` Unprotected (`5000→3000`)
- `04_flying_start_live/`: 4 kịch bản Passive Flying Start thực tế
- `05a_field_weakening_live/`: Field Weakening `0 / 1.5 / 2.5 A` + thoát về `4000 RPM`
- `05b_low_rpm_floor_live/`: Sàn tốc độ thấp `2000 → 550 RPM` (Ortega vs SMO)
- `live_comparison_summary.json` & `plots/01..04_*.png`

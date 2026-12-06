# Báo Cáo Kiểm Chứng Phần Cứng Sau Sửa Pha W & Phân Tích Vòng Kín FOC (`2026-12-07`)

- **Thiết bị:** `ESC_BTL_01122026` (STM32F401CCU6 Black Pill, `COM23`) + Motor A2212 1000KV (không tải, adapter `12 V` không hạn dòng)
- **Can thiệp phần cứng đã thực hiện:**
  1. Đo kiểm linh kiện Pha W (`D5, D6, R20, R22, C13, C14`) — xác nhận bình thường.
  2. Hàn dây câu `MGND` ngắn trực tiếp tại Pha W (`U7.3 / C13-C14 MGND` ↔ `Q6.3`) để khép vòng hồi tiếp chữ U `~18 cm → ~2 cm`, và hàn tụ lọc nguồn cục bộ ngay sát `Q5.3 (12V_MBUS)` – `Q6.3 (MGND)`.
  3. Đảo 2 dây `MOTOR_V ↔ MOTOR_W` trên cầu đấu `J2`.
- **Firmware kiểm chứng:** `3.1.0-foc-f401` → nâng cấp lên **`3.2.0-foc-f401`** sau khi phân tích dữ liệu vòng kín.

---

## 1. Kết quả kiểm chứng phần cứng sau khi câu dây `MGND` + tụ lọc Pha W

### 1.1. So sánh trực tiếp bài test `FOC_OPEN 1000 mV, 1200 eRPM` (CW & CCW)

| Chỉ tiêu | Trước khi sửa Pha W | Sau khi sửa Pha W |
|---|---:|---:|
| Số xung bắn thông (`I_W < -1.0 A`) | **3 xung CW + 3 xung CCW** | **0 xung (CW & CCW)** |
| `V_bus` nhỏ nhất | Tụt xuống **`10.44 V`** | Giữ vững **`12.013 – 12.044 V`** |
| `I_Total` lớn nhất | Vọt lên **`+15.25 A`** | Chỉ **`+325 – +350 mA`** |
| `I_V / I_W` đỉnh | Nhiễu vọt **`-20.45 A`** | Sin sạch **`±2.50 A`** |

### 1.2. Kiểm tra biên dòng cao (`FOC_OPEN 1250 mV, 1500 eRPM` & `FOC_RPM` tới `7.5 A`)
- `FOC_OPEN 1250 mV` CW (`open_1250mv_cw.csv`) & CCW (`open_1250mv_ccw.csv`): dòng pha đạt **`±4.45 A` (đỉnh `+4.60 A`)**, `I_W` xuống **`-3.85 A`** mà `V_bus` vẫn **`11.982 – 12.044 V`**, `I_Total ≤ 750 mA`, **0 lỗi**.
- Trong bài test vòng kín, dòng pha thậm chí chạm **`7.50 A`** liên tục qua `710` khung đo (`foc_rpm_cw_steps.csv`, `foc_rpm_ccw_2000.csv`) mà `V_bus ≥ 11.883 V`, **0 lỗi `OCP_PHASE`**.

### 1.3. Quét lại ngưỡng Dead-Time @ 16 kHz (`PWM,ALL,500`, `sweep_dt_postmod.py`)

| Dead-Time @ 16 kHz | `I_Total` TB trước sửa | `I_Total` TB sau sửa | `V_bus` min sau sửa |
|---:|---:|---:|---:|
| `3000 ns` | `0..+42 mA` | **`+39.1 mA`** | `12.018 V` |
| `2400 ns` | `+183 mA` | **`+34.4 mA`** | `12.023 V` |
| `2000 ns` | `+312 mA` | **`+67.2 mA`** | `12.018 V` |
| `1600 ns` | `+339 mA` (`1500 ns`) | **`+62.5 mA`** | `12.002 V` |
| **`1200 ns`** | *(không đạt)* | **`+46.9 mA`** | `12.018 V` |
| **`1000 ns`** | `+408 mA` (`20 kHz`) | **`+42.2 mA`** | `12.023 V` |
| **`800 ns`** | `+732 mA` (`600 ns`) | **`+42.2 mA`** | `12.013 V` |

**Kết luận phần cứng:** Lỗi bắn thông Pha W đã được **xử lý dứt điểm 100%**. Có thể hạ dead-time phần cứng từ `3000 ns` xuống **`1200 ns`** (vẫn dư `50%` biên an toàn so với ngưỡng `800 ns` đã đo).

---

## 2. Nhận dạng thông số thật & Phát hiện nguyên nhân vòng kín `v3.1.0` khóa ảo ở `~1340 RPM`

### 2.1. Thông số thực đo mới của động cơ A2212 trên mạch đã sửa
1. **`FOC_IDENT` 2 điểm (`0.8 A → 1.8 A`, `foc_ident.csv`):**
   - Mức thấp: `I_d = 851.7 mA`, `V_d = 922.1 mV`
   - Mức cao: `I_d = 1809.6 mA`, `V_d = 1041.3 mV`
   - **Điện trở pha vi phân:** **`R_s = 124.4 mΩ`** (khớp `1%` với `123 mΩ` đo ở 6-step!)
   - **Sụt áp dead-time biến tần (`3000 ns @ 16 kHz`):** **`V_dt_intercept = 816.1 mV`** (lý thuyết `(4/3) × (3.0/62.5) × 12.03 V = 770 mV` + bất đối xứng FET).
2. **Từ thông nam châm vĩnh cửu `ψ_f` đo trực tiếp từ `IF_RAMP` (`fit_flux.py`):**
   - Chiều CW (`583 → 807 RPM`): `V_d ≈ -620 mV` tại `513 rad/s` → **`ψ_f ≈ 1208 µWb`**
   - Chiều CCW (`-549 → -853 RPM`): `V_d ≈ -645 mV` tại `520 rad/s` → **`ψ_f ≈ 1240 µWb`**
   - Giá trị trung bình thực đo **`ψ_f ≈ 1200 µWb`** (`~925 KV` hiệu dụng dây-dây), trong khi `v3.1.0` đang để `788 µWb` (nhỏ hơn thực tế `1.52×` do chia `√3` thay vì `√(3/2)`).

### 2.2. Vì sao `v3.1.0` giữ `rpm_est ≈ 1340 RPM` và `I_q = 6 A` dù đặt `2500 / 3500 RPM`
- `v3.1.0` để `deadtime_frac = 0` và đưa trực tiếp điện áp đặt `v_cmd` (chưa trừ `V_dt = 816 mV`) vào **Ortega Flux Observer**.
- Do `V_dt` luôn cùng pha với dòng `I_q`, observer nhìn thấy một **sức phản điện động ảo (phantom BEMF) ≈ `816 mV`** ngay cả khi rotor mất đồng bộ → tính ra tốc độ ảo:
  $$\text{RPM}_{\text{ảo}} = \frac{V_{dt} \cdot 60}{2\pi \cdot 7 \cdot 0.000788} \approx 1364\text{ RPM}$$
  (thực đo trên `COM23`: **`1330–1400 RPM`**, với `V_q = 1516 mV ≈ V_dt (816 mV) + R_s·6A (744 mV) + 0 mV BEMF`).
- Đã tái hiện **chính xác 1-1** lỗi này trong mô phỏng SIL (`D:\Antigravity\2026-12-07\foc_v32_sil\repro_phantom_lock.c`).

---

## 3. Các nâng cấp trong Firmware **`v3.2.0-foc-f401`**
1. **Hạ dead-time phần cứng `3000 ns → 1200 ns` (`DTG = 0x65` → `1202 ns`):** giảm sụt áp dead-time từ `816 mV` xuống `~320 mV`, vẫn dư `50%` biên an toàn trên ngưỡng `800 ns`.
2. **Mô hình trừ `V_dt` riêng cho Observer (`obs_dt_frac = 0.022f`):** trừ `v_dt_obs(i_abc)` **chỉ vào đầu vào điện áp của Ortega Observer** (giữ nguyên `deadtime_frac = 0` trên đầu ra SVPWM nên miễn nhiễm 100% với dao động tự kích ở dòng thấp).
3. **`FOC_IDENT` tự hiệu chuẩn đồng thời `R_s` và `obs_dt_frac`** từ độ dốc & giao điểm 2 mức dòng (`0.8 A → 1.8 A`).
4. **Cập nhật thông số thật A2212:** `R_s = 124 mΩ`, `ψ_f = 1200 µWb`, `OBS_MIN_LOCK_OMEGA = 350 rad/s`, kẹp duty `5%..95%`.
5. **Chuyển giao không giật (Bumpless Handover):** xoay vector tích phân `(id_integrator, iq_integrator)` từ hệ trục `IF_RAMP` sang hệ trục rotor observer khi bàn giao vào vòng kín.
6. **Xác minh SIL 16 kHz:** bám `2500 → 3500 RPM` với sai số `< 0.5 RPM` ngay cả ở dead-time `1200 ns`, `+30%` lệch `obs_dt_frac`, và trường hợp cực đoan `3000 ns` (`dt_frac = 0.051`) sau `FOC_IDENT`.

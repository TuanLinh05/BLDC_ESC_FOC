# Báo cáo Đo thực tế Mạch thật (`COM23`): FOC v3.8.0 (Torque/Accel FF + Anti-Cogging 256-Bin) vs Six-Step

- **Ngày đo:** 2026-12-08 (100% dữ liệu đo trực tiếp trên phần cứng thật `COM23`, `V_bus = 12.09–12.24 V`, `0` lỗi `fault = 0x00`)
- **Firmware:** **`3.8.0-foc-f401`** (STM32F401CCU6, Flash `124,612 / 131,072 B = 95.07%`, RAM `57,728 / 65,536 B = 88.09%`, Zephyr 3.7.0, TIM1 16 kHz Center-Aligned SVPWM / 6-Step 1202 ns dead-time, 3 kênh shunt inline INA240 `40 mV/A`, cảm biến góc từ tính MT6701 14-bit I2C1 `400 kHz`), động cơ không tải **A2212 1000KV (`7 PP = 14 cực / 12 rãnh`)**.
- **Tham số đồng nhất:** `spd_kp = 2000 µA/RPM`, `pos_kp = 6.0 RPM/deg`, `pos_ki = 45.0`, `pos_kd = 0.15`, `curr_bw = 350 Hz`, `enc_zero = 288.655°`, `enc_dir = -1` (đã lưu Flash Sector 5: `OK,FOC_SAVE,1,0`).

---

## 1. Bảng tổng hợp Kết quả Đo thực tế Bộ 10 Đồ thị Báo cáo (`run_live_report_bench.py`, `v3.8.0-foc-f401`)

| Mã Test | Kịch bản đo thực tế trên `COM23` | Sai số vị trí `e_θ` (RMS / Max / Tĩnh cuối) | Sai số vận tốc `e_ω` (RMS) | Ghi chú vật lý nổi bật |
|---|---|---|---|---|
| **FOC-1** | Xung vuông dòng $i_{d,\text{ref}}$ **`100 Hz`** (`0 ↔ +1.5 A`, $i_q \approx 0$, đo **`16 kHz`**) | Rotor đứng yên tuyệt đối | — | **`t_r(10→90%) ≈ 1.31 ms`** (nhanh hơn `25%` so với `v3.7.0` nhờ bù dead-time theo dòng đặt), `0%` vọt lố |
| **FOC-2A** | Quỹ đạo **Hình thang** `0° → 360° → 0°` (`180 RPM`) — **KHÔNG FF (`FF = 0%`, tắt LUT)** | **`19.42°`** / **`38.53°`** / `0.04°` | `54.6 RPM` | Bộc lộ rõ bậc trễ bám hàm dốc `~38°` khi không có FF |
| **FOC-2B** | Quỹ đạo **Hình thang** `0° → 360° → 0°` (`180 RPM`) — **`FF = 100%` + Torque/Accel FF + Anti-Cogging** | **`1.01°`** / **`2.62°`** / **`0.09°`** | **`17.9 RPM`** | **Giảm `19.2×` RMS & `14.7×` Max** so với `FF=0%` (và giảm **`5.2×`** so với `v3.7.0` `5.22°`); dòng pha sin mượt (`±0.4 A`) |
| **FOC-3A** | *(Nâng cấp)* Quỹ đạo **Hình sin `0.5 Hz`** (`0° ↔ 360°`, đỉnh `94.25 RPM`) — **`FF = 0%`, tắt LUT** | **`16.16°`** / **`24.57°`** / `0.24°` | `29.4 RPM` | Trễ pha rõ so với sin đặt; sai số hình sin biên độ `±24.6°` |
| **FOC-3B** | *(Nâng cấp)* Quỹ đạo **Hình sin `0.5 Hz`** (`0° ↔ 360°`) — **`FF = 100%` + Torque/Accel FF + Anti-Cogging** | **`1.33°`** / **`4.33°`** / **`0.15°`** | **`11.7 RPM`** | **Giảm `12.2×` RMS** so với `FF=0%` (và giảm **`5.1×`** so với `v3.7.0` `6.79°`), vận tốc sin mượt qua điểm `0 RPM` |
| **6STEP-1/2** | **Sensored Six-Step** (`120°`, MT6701) — cùng Quỹ đạo **Hình thang** `FF = 100%` + Anti-Cogging | **`1.69°`** / **`5.59°`** / `0.07°` | `30.8 RPM` | Đếm chính xác **`42` lần chuyển mạch / 1 vòng `360°`** (`@ 1 kHz`); gai chuyển mạch `±1.0 A`, sai số vị trí & vận tốc vẫn cao gấp `1.7×` FOC |

---

## 2. Kết quả Tách bạch A/B/C: Torque/Accel FF & Tự học Bù Cogging 256-Bin (`run_v380_anticog_bench.py` @ `200 Hz TRJ`)

- **Tự học Anti-Cogging 256-bin (`FOC_CAL_COGGING`, 2 chiều CW + CCW @ `±15 RPM` trong `8.75 s`):**
  - Học được bảng 256 bin với đỉnh **`308 mA`**, **`RMS = 130 mA`**, giá trị trung bình DC **`-0.25 mA`** (triệt tiêu >99% ma sát Coulomb).
  - Phổ hài không gian (FFT 256 bin) chỉ rõ các bậc đặc trưng của cấu trúc **12N14P A2212**: bậc **14** (`2×PP`, **`148 mA`**), bậc **12** (`N_slots`, **`79 mA`**), bậc **36** (`3×12`, **`60 mA`**), bậc **28** (`4×PP`, **`28 mA`**), bậc **7** (`1×PP`, **`27 mA`**).

| Kịch bản @ `200 Hz TRJ` | A: `FF = 0%` (P thuần) | B: `FF = 100%` (Torque/Accel + Vel PI, **Tắt LUT**) | C: `FF = 100%` + **Bật Anti-Cogging LUT** | Tác dụng riêng của Anti-Cogging (C vs B) |
|---|---:|---:|---:|---|
| **Hình thang `180 RPM`** (`e_θ` RMS / Max / `e_ω` RMS) | `19.74°` / `39.70°` / `33.17 RPM` | `1.18°` / `6.76°` / `15.63 RPM` | **`1.14°` / `4.13°` / `8.36 RPM`** | **-38.9% đỉnh sai số vị trí**, **-46.5% gợn vận tốc** |
| **Hình sin `0.5 Hz`** (`e_θ` RMS / Max / `e_ω` RMS) | `17.11°` / `25.10°` / `33.23 RPM` | `2.60°` / `9.15°` / `26.46 RPM` | **`1.32°` / `5.27°` / `10.82 RPM`** | **-49.4% RMS vị trí**, **-42.4% đỉnh**, **-59.1% gợn vận tốc** |
| **Vòng tốc độ `CLOSED_RPM 60 RPM`** (200 Hz PI + DOB) | — | `37.76 RPM` std | `41.27 RPM` std | Không giảm thêm do vòng `CLOSED_RPM` chạy ở `200 Hz` kèm `DOB` (giao thoa với LUT `16 kHz` ở hài 14 Hz); cải thiện mạnh nhất nằm ở vòng `CLOSED_POS 16 kHz` |

---

## 3. Danh mục Toàn bộ 14 Biểu đồ Báo cáo (`plots/`, 160–180 DPI)

1. **FOC-1 — Đáp ứng dòng `Id` xung vuông `100 Hz` (`16 kHz`):** [01_foc_id_square_100hz.png](plots/01_foc_id_square_100hz.png)
2. **FOC-2A — Hình thang `FF = 0%` (đủ 6 đồ thị):** [02a_foc_trap_ff0_6panels.png](plots/02a_foc_trap_ff0_6panels.png)
3. **FOC-2B — Hình thang `FF = 100%` + Anti-Cogging (đủ 6 đồ thị):** [02b_foc_trap_ff100_6panels.png](plots/02b_foc_trap_ff100_6panels.png)
4. **FOC-2 A/B — So sánh trực tiếp Hình thang `FF = 0%` vs `FF = 100%`:** [02_foc_trap_ff0_vs_ff100.png](plots/02_foc_trap_ff0_vs_ff100.png)
5. **FOC-3A (Nâng cấp) — Hình sin `0.5 Hz` `FF = 0%` (đủ 6 đồ thị):** [03a_foc_sin_ff0_6panels.png](plots/03a_foc_sin_ff0_6panels.png)
6. **FOC-3B (Nâng cấp) — Hình sin `0.5 Hz` `FF = 100%` + Anti-Cogging (đủ 6 đồ thị):** [03b_foc_sin_ff100_6panels.png](plots/03b_foc_sin_ff100_6panels.png)
7. **FOC-3 A/B (Nâng cấp) — So sánh Hình sin `FF = 0%` vs `FF = 100%`:** [03_foc_sin_ff0_vs_ff100.png](plots/03_foc_sin_ff0_vs_ff100.png)
8. **6STEP-1 — Chuyển mạch `42` bước/vòng + Zoom 1 chu kỳ điện + PWM 3 pha:** [04_sixstep_commutation_42_and_pwm.png](plots/04_sixstep_commutation_42_and_pwm.png)
9. **6STEP-2 — Hình thang Six-Step (đủ 6 đồ thị: Vị trí, Sai số, Vận tốc, PWM, `Ia/Ib/Ic`):** [05_sixstep_trapezoid_6panels.png](plots/05_sixstep_trapezoid_6panels.png)
10. **Đối chiếu trực tiếp FOC vs Six-Step trên cùng Quỹ đạo Hình thang:** [06_foc_vs_sixstep_head_to_head.png](plots/06_foc_vs_sixstep_head_to_head.png)
11. **v3.8.0 — Bản đồ Cogging 256-bin tự học (360°) & Phổ FFT hài không gian 12N14P:** [11_v380_learned_cogging_map_256bins.png](plots/11_v380_learned_cogging_map_256bins.png)
12. **v3.8.0 — Tách bạch A/B/C Hình thang (`200 Hz TRJ`): `FF=0%` vs `FF=100% (LUT OFF)` vs `FF=100% + Anti-Cogging`:** [12_v380_trap_abc_torque_ff_anticog.png](plots/12_v380_trap_abc_torque_ff_anticog.png)
13. **v3.8.0 — Tách bạch A/B/C Hình sin `0.5 Hz` (`200 Hz TRJ`): `FF=0%` vs `FF=100% (LUT OFF)` vs `FF=100% + Anti-Cogging`:** [13_v380_sin_abc_torque_ff_anticog.png](plots/13_v380_sin_abc_torque_ff_anticog.png)
14. **v3.8.0 — Khảo sát vòng tốc độ `CLOSED_RPM 60 RPM` (LUT OFF vs ON):** [14_v380_rpm60_anticog_ab.png](plots/14_v380_rpm60_anticog_ab.png)

*(Dữ liệu thô CSV đầy đủ nằm trong `raw/`, kịch bản tái lập tại `run_live_report_bench.py` và `run_v380_anticog_bench.py`, tóm tắt JSON tại `live_bench_summary.json` và `v380_summary.json`.)*

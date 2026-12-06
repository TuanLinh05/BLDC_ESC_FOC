# FOC v3.3.0 (Hướng 2 — Advanced Sensorless FOC) — Verification Report

- **Ngày thực hiện:** `2026-12-07`
- **Firmware mục tiêu:** `v3.3.0-foc-f401` (`esc_foc_zephyr_f401`)
- **Dữ liệu gốc dùng để hiệu chuẩn mô hình & replay:**
  - `2026-12-07_FOC_v3.2_Benchmark_vs_6Step` (đo thực tế qua `COM23` trên STM32F401CCU6 + A2212 1400KV + Adapter 12V)
  - `2026-12-06` (dữ liệu 6-Step gốc — profile `2200 → 3200 → 4200 → 2600 → 3600 → 2000 RPM`)
- **Phương pháp kiểm chứng:** Biên dịch trực tiếp mã nguồn **C99 production** (`esc_foc_ctrl.c`, `esc_foc_observer.c`, `esc_foc_smo.c`, `esc_foc_math.c`) chạy kiểm chứng SIL + replay trên mô hình động cơ/adapter đã hiệu chuẩn từ dữ liệu thật (`Rs = 105 mΩ`, `Ls = 25 µH`, `ψ_f = 895.1 µWb`, `obs_dt_frac = 0.0213`, `V_bus = 12.011 V`, `C_bus = 3000 µF`, nhiễu `INA240 σ = 30 mA`, trễ preload 1 tick của TIM1).

> **Lưu ý trung thực (Epistemic Humility):** Toàn bộ TC1–TC7 dưới đây chạy trực tiếp trên mã C99 production của `v3.3.0-foc-f401` gắn vào mô hình vật lý hiệu chuẩn từ dữ liệu đo thật ngày `2026-12-07` (và replay 10 điểm làm việc thật `739–8501 RPM`). Firmware `v3.3.0-foc-f401` đã biên dịch sạch ra `dist/esc_foc_f401_zephyr.hex` và **chưa được nạp trực tiếp lên STM32F401 trên COM23** — cần người dùng nạp `.hex` và test nhanh thực tế trên mạch.

---

## 1. Tóm tắt kết quả 7 bộ Testcase (TC1 – TC7)

| Testcase | Hạng mục Hướng 2 | Kết quả định lượng đo được | Trạng thái |
|---|---|---|---|
| **TC1** | **Auto-ID v2** (`FOC_IDENT` + `FOC_IDENT_FLUX` + `FOC_GET_ID`) trên 5 góc phần cứng (`15–60 µH`, `1200–3000 ns` DT, `+30 mA` noise) | `Rs`: sai số `0.0%`; `obs_dt_frac`: `0.0%`; `Ls` (DFT 2 kHz): `-3.7% .. -4.8%`; `ψ_f` (I-f động): `+1.6% .. +4.9%` (**5/5 PASS**) | **PASS** |
| **TC2** | **Ramp Slew Limiter (`6000 RPM/s`) + Bus-Pumping OVP 16 kHz (`12.8–13.6 V`)** trên Adapter 12V có diode chặn (`C_bus = 3000 µF`, giảm tốc đột ngột `6000 → 1500 RPM`) | `v3.2` không bảo vệ: đỉnh **`17.912 V`**; `v3.3` có bảo vệ: đỉnh **`12.009 V`** (giảm **`5.90 V`**), về đúng `1500.3 RPM`, `0` lỗi | **PASS** |
| **TC3** | **Passive Sensorless Flying Start** (lắng nghe BEMF `35 ms` trên `U_U, U_V, U_W` với `MOE=0` & tỷ lệ star `148/24` + bù RC `16.2 µs`) | CW `+3200 RPM`: bắt đồng bộ trong **`35.0 ms`**, `I_peak = 0.94 A` vs không Flying Start `1000 ms`, `I_peak = 12.17 A` (**giảm sốc dòng `12.9×`**, nhanh hơn `28.6×`). CCW `-3000 RPM` & thấp `1100 RPM`: bắt `35.0 ms` (`0.79–0.91 A`). Đứng yên & ngược chiều: từ chối bắt giả an toàn, phục hồi `0` lỗi | **PASS** |
| **TC4** | **Field Weakening (`I_d < 0`, giới hạn dòng tròn)** trên A2212 (`25 µH`) & động cơ `60 µH` | A2212 (`25 µH`): `9170 → 10183 RPM` (**`+11.0%`** @ `I_d,fw = -3.5 A`, khớp lý thuyết `+10.8%`). Motor `60 µH`: `9329 → 11547 RPM` (**`+23.8%`**). Tự thoát sạch về `I_d = 0.000 A` khi giảm xuống `4000 RPM` | **PASS** |
| **TC5** | **Dual Sensorless Observer: Ortega vs Continuous-Boundary SMO (`sensor=3`)** trên đúng profile 6-Step + trễ TIM1 + `+30 mA` noise | **Ortega:** `MAE = 1.41 RPM`, lệch pha `2.53°`, sàn tốc độ `498.1 RPM`. **SMO:** `MAE = 1.41 RPM`, lệch pha `2.93°`, sàn tốc độ `500.4 RPM` | **PASS** |
| **TC5D** | **Replay 10 điểm làm việc thật trên COM23 (`2026-12-07`, `738.8 – 8501.4 RPM`)** qua cả 2 bộ quan sát C99 | **10/10 điểm LOCKED** ở cả Ortega và SMO; sai số tốc độ `≤ 0.01 RPM`; lệch pha điện **`0.01°–0.05°`** (Ortega) & **`0.04°–0.10°`** (SMO) dưới nhiễu `30 mA` | **PASS** |
| **TC6** | **Bù trễ số `1.0 · ω_e · T_s` (khớp TIM1 `RCR=0`)** với trễ preload TIM1 (bước dòng `I_q: 0.8 → 3.0 A` tại `2000–8500 RPM`) | Đỉnh xuyên âm trục d (`|I_d|`) giảm mạnh ở tốc độ cao: tại `8500 RPM` giảm từ **`1001 mA → 509 mA`** (**`-49.2%`**) | **PASS** |
| **TC7** | **Đánh giá trung thực tính khả thi HFI (Saliency Probe `2 kHz DFT`)** | A2212 SPMSM (`L_q/L_d = 1.02`): đo được `ratio = 1.020 < 1.15` → **KHÔNG khả thi HFI** (nên dùng I-f + Flying Start). IPM (`L_q/L_d = 1.52`): đo được `ratio = 1.529 ≥ 1.15` → **HFI khả thi** | **PASS (Gated)** |

---

## 2. Cấu trúc thư mục dữ liệu

- `calibrated_plant_model.json`: Thông số mạch & động cơ trích xuất từ dữ liệu đo thật ngày `2026-12-07`.
- `verification_summary.json`: Bản tóm tắt JSON toàn bộ kết quả TC1–TC7.
- `tc1_auto_ident.csv`, `tc2_bus_pumping_ab.csv`, `tc3_flying_start.csv`, `tc4_field_weakening.csv`, `tc5_ortega_vs_smo_pi.csv`, `tc5d_real_data_replay.csv`, `tc6_delay_comp_ab.csv`, `tc7_hfi_saliency_probe.csv`: Dữ liệu thô từng testcase.
- `plots/`:
  - `01_auto_ident_and_hfi_saliency.png`
  - `02_bus_pumping_and_flying_start.png`
  - `03_field_weakening_and_delay_comp.png`
  - `04_ortega_vs_smo_and_real_replay.png`
- `scripts/`:
  - `extract_real_plant_model.py`
  - `huong2_data_bench.c`
  - `plot_huong2_results.py`

# Báo Cáo Kiểm Định Thực Nghiệm Toàn Diện & So Sánh Đa Thế Hệ — FOC `v3.5.0-foc-f401` (`COM23`)

- **Thời điểm thu thập:** `2026-12-07` (`23:02 – 23:12`, GMT+7)
- **Bo mạch & Công suất:** `ESC_BTL_01122026` (`STM32F401CCU6` Black Pill `84 MHz`, `FLASH->ACR = 0x0702`, 6 MOSFET `IRF4905`/`IRF3205`, driver `TC4428A`, 4× `INA240A1DR` shunt `2 mΩ / 40 mV/A`, đã có dây câu `MGND` + tụ lọc Pha W)
- **Động cơ & Tải:** BLDC **A2212 1000KV** (`12N14P`, `7` cặp cực, **không tải / tháo cánh quạt**, chưa gắn encoder `MT6701`: `ENC_INFO = 0,0,0,0,0,1`)
- **Nguồn cấp:** Bench / Adapter `12 V` (`V_bus` không tải `11,998.0 ± 5.68 mV`, `V_DDA = 3,271.0 mV`)
- **Firmware thực đo:** **`3.5.0-foc-f401`** (`COM23`, `USB VID:PID=0483:5740`, `16.000 kHz` Center-Aligned SVPWM, `1202 ns` dead-time phần cứng, `g_esc_foc_sin_lut` đặt trong SRAM `0-WS`, `IQ/VD/VQ` Scope khóa pha `THETA0` / `STEP` không dùng `irq_lock`)
- **Bộ dữ liệu đối chiếu lịch sử (cùng bo mạch & cùng động cơ A2212):**
  - `2026-12-06_A2212_1000KV_Sensorless_v2.4` — Sensorless **6-Step BEMF** (`v2.4.0`)
  - `2026-12-07_FOC_v3.2_Benchmark_vs_6Step` — Sensorless **FOC `v3.2.0`** (Ortega, `ψf = 854 µWb` tinh chỉnh tay)
  - `2026-12-07_FOC_v3.3_Live_HW_Verification` — Sensorless **FOC `v3.3.0`** (Ortega & SMO, Auto-ID v2, Bus-Pumping OVP, Flying-Start, Field Weakening)
  - `2026-12-07_FOC_v3.5_Waveform_and_Scope_Verification` — Mô phỏng **SIL C99 `v3.5.0`** (để đối chiếu trung thực SIL vs phần cứng thật)

---

## 1. Tóm tắt kết quả tổng quát (9 Testcases + Bài xác minh bổ sung)

| Mã TC | Nội dung kiểm định thực tế trên `COM23` | Kết quả chính thực đo | Trạng thái |
|---|---|---|---|
| **TC1** | Nhiễu nền IDLE, 0V Silicon Bench (`DWT->CYCCNT`), Auto-ID v2 × 2, Flash Sector-5 NVM v2 | `V_bus = 11,998.0 ± 5.68 mV`; `0V HYBRID = 37.4 / 39.4 µs`, `Obs = 27.2 µs`, `SMO = 31.7 µs`, `Scope = 3.8 µs`; **Auto-ID lặp lại khớp 100% 2/2 lần** (`Rs=115 mΩ, Ls=15 µH, ψf=959 µWb, DT=19‰, flags=0x07`); **NVM Save→Mutate→Load khôi phục chính xác 100%** (`slot 0→1→…→4`) | **PASS** |
| **TC2** | Biên dạng 6 bậc lịch sử (`2200→3200→4200→2600→3600→2000 RPM`) trên cả 3 Observer + A/B `H6` | Cả 4 cấu hình khóa `16,008 Hz`, `0` lỗi. **Công suất không tải giảm `~40–50%`** so với `v3.3` Ortega (`2.465–2.710 W` vs `4.49 W`). **`v3.5 SMO` đạt `MAE = 3.45 RPM`, `σ = 25.05 RPM`, `vọt lố = 116 RPM`, `ISR = 31.7/35.2 µs`** | **PASS** |
| **TC3** | Quét sàn tốc độ thấp (`2000 → 550 RPM`) cho `Ortega`, `SMO`, `HYBRID` & `HYBRID Low-Noise` | `HYBRID` mặc định khóa `100%` tới `739.8 RPM`, `95.4%` tại **`622.5 RPM`**; qua vùng trộn `1400–2200 RPM` mượt (`σ = 18.8 RPM @ 1600`). Tắt `DT_ff + DOB` ở không tải giúp `HYBRID` khóa **`100%` tới `655.5 RPM`** và đạt **`σ = 15.5 RPM @ 850 RPM`** (`6×` mịn hơn!) | **PASS** |
| **TC4** | Đối xứng hai chiều CW/CCW (`±1500, ±2500, ±3500, ±4500 RPM`, `HYBRID`) & khớp BEMF độc lập | Sai lệch đối xứng CW/CCW chỉ **`0.087% – 0.389%`**. Khớp tuyến tính `|V_dq|` vs `ω_e` cho **`ψf = 914.7 µWb`, `V_0 = -2.7 mV`, `R² = 0.99973`** (khớp `4.8%` với Auto-ID `959 µWb`) | **PASS** |
| **TC5** | Ma trận Scope `16 kHz` `THETA0` (`11/11` lần chụp ở `3000` & `2000 RPM`: `v3.4` vs `DT=12` vs `H6=350/700`, `1×/4×/8×`) | **`5,632 / 5,632` mẫu (`0` gói rơi / `0` phải bù)**. Tại `3000 RPM (4×)`: `DT=12` giảm `H5+H7` từ `36.3 → 27.0 mA` (`THD57`: `29.2% → 13.9%`) và tăng `SNR` `+4.71 dB`. Trung bình hóa `8×` tăng **`SNR +11.02 dB`** (`3000 RPM`) và **`+11.23 dB`** (`2000 RPM`, HF giảm `3.28–4.07×`) | **PASS** |
| **TC6** | Chụp động `8 kHz` kích phần cứng `SCOPE_TRIG_STEP` (`3000 → 4200 RPM`, `decim=2, trig=2`) | Lần đầu chụp thành công trên phần cứng thật: **`512/512` mẫu**, cửa sổ `64.0 ms`, `RPM: 2,961.3 → 3,328.4` (`+367.1 RPM` ⇒ gia tốc thực **`5,736 RPM/s`**, khớp `6,000 RPM/s` slew trong `4.4%`!), `I_q` đỉnh `949 mA`, `V_bus = 11.85–12.25 V` | **PASS** |
| **TC7** | Stress test không giật: `5×` chụp & USB dump `16 kHz` liên tiếp ở `3000 RPM HYBRID` | **`2,560 / 2,560` mẫu (`0` rơi/bù)**, tốc độ trước/trong dump **`2,996.3 ± 40.8 → 3,000.6 ± 45.8 RPM`**, `ISR_max = 40.5 µs`, `DMA = 16,005–16,011 Hz`, `0` lỗi | **PASS** |
| **TC8** | Bảo vệ Bus-Pumping OVP (`5000→2500 RPM`) & Passive Flying-Start (`CW`, `CCW`, đứng yên) | **TC8A:** `V_bus = 11,945–11,997 mV` (**`swing = 52 mV`**, ổn định hơn `44.2×` so với `v3.2` sập `2,300 mV`). **TC8B:** `CW (0.30 s)` bắt trực tiếp **`44.3 ms`** (`I_tot = 425 mA`); `CCW (0.15 s)` bắt trực tiếp **`64.6 ms`** (`I_tot = 400 mA`); `CCW (0.30 s)` & đứng yên lùi về `ALIGN→I-f` an toàn (`0` lỗi) | **PASS** |
| **TC9** | Leo trần tốc độ `HYBRID`: Linear SVPWM (`mod=900`) → Overmodulation (`mod=1040`) → Field Weakening (`1.5 A` / `2.5 A`) | **Kỷ lục phần cứng mới: `10,891.8 ± 12.2 RPM`** (`Lin 900`: `9,810.2` → `OVM 1040`: `10,511.1` `[+7.14%]` → `OVM+FW 1.5 A`: **`10,891.8 RPM` `[+11.03%]`**, lặp lại `10,814 RPM`). Đẩy tiếp `OVM 104% + FW=2.5 A` kích bảo vệ **`OCP_PHASE (0x02)`** cắt 6 MOSFET tức thời không hỏng phần cứng (`V_bus = 12,007 mV`) | **PASS (kèm biên giới hạn an toàn)** |

> **Trạng thái bo mạch sau khi kết thúc toàn bộ thí nghiệm:** Đã xóa cờ bảo vệ, khôi phục mặc định an toàn (`mod_max=900, FW=0, DT=12, H6=700`), lưu Flash (`OK,FOC_SAVE,5,4` / `OK,FOC_LOAD,5,4`) và xác nhận `IDLE (mode=0, fault_mask=0x00, V_bus=12,007 mV)`.

---

## 2. So sánh định lượng 4 thế hệ Firmware trên phần cứng thật (`v2.4` → `v3.2` → `v3.3` → `v3.5`)

![Tiến hóa 4 thế hệ firmware](plots/01_4gen_evolution_comparison.png)

| Chỉ tiêu đo trực tiếp trên `ESC_BTL_01122026` | 6-Step `v2.4` (`2026-12-06`) | FOC `v3.2` Ortega (`ψf=854`) | FOC `v3.3` Ortega | FOC `v3.3` SMO | **FOC `v3.5` Ortega** | **FOC `v3.5` SMO** | **FOC `v3.5` HYBRID** |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Sàn tốc độ thấp khóa kín (`RPM`)** | `1,691` | `738.8` (`100%`) | `648.4` (`100%`) | **`549.6`** (`94.3%`) | `659.9` (`98.6%`) | `748.5` (`100%`) / `647.7` (`89.9%`) | **`622.5`** (`95.4%`) / **`655.5`** (`100%`, `DT=0,DOB=0`) |
| **Trần tốc độ ổn định @ 12 V (`RPM`)** | `~6,400` | `8,501.4` | `9,942.8` (`FW=0`) / `10,257.8` (`FW=2.5A`) | *(dùng chung)* | *(dùng chung)* | *(dùng chung)* | **`10,511.1`** (`OVM 104%`) → **`10,891.8`** (`OVM+FW 1.5A`) |
| **Tỷ số dải tốc độ (`max / min`)** | `3.8 : 1` | `11.5 : 1` | `15.8 : 1` | **`18.7 : 1`** | `16.5 : 1` | `16.8 : 1` | **`17.5 : 1`** (`622.5 → 10,891.8 RPM`) |
| **Profile 6 bậc (`2200..4200`): `MAE` (`RPM`)** | `17.1` | **`1.8`** *(tinh chỉnh tay)* | `3.68` | `12.57` | `4.63` | **`3.45`** *(giảm `3.6×` vs v3.3!)* | `6.48` (`H6=700`) / `4.07` (`H6=0`) |
| **Profile 6 bậc: Độ rung TB `avg σ_RPM` (`RPM`)** | `141.5` | `26.5` | **`20.57`** | `22.67` | `44.37` | **`25.05`** | `40.23` (`H6=700`) / `51.22` (`H6=0`) |
| **Profile 6 bậc: Công suất TB `P_in` (`W`)** | `~3.80` | `~3.85` (`2.8–4.9`) | `4.49` (`3.50–5.85`) | `3.25` (`2.50–5.13`) | **`2.71`** (`1.70–4.16`) | **`2.60`** (`1.51–3.81`) | **`2.53`** (`H6=700`) / **`2.47`** (`H6=0`) |
| **Profile 6 bậc: Vọt lố lớn nhất (`RPM`)** | `320` | `557` | `~150` | `~120` | `200` | **`116`** | `171` |
| **Sốc áp Bus-Pumping (`5000 → 2500/3000`)** | Không phanh | Hiccup `2,300 mV` (`9.713 V`) | **`42 mV`** | `124 mV` | `88 mV` (profile) | `82 mV` (profile) | **`52 mV`** (`11,945–11,997 mV`, **`44.2×` ổn định hơn**) |
| **Passive Flying-Start (bắt trớn BEMF)** | Không | Không | `~31 ms` CW / `16 ms` CCW | `~35 ms` CW | *(dùng chung)* | *(dùng chung)* | **CW `44.3 ms`**, **CCW `64.6 ms`**, đứng yên tự lùi `ALIGN→I-f` |
| **Auto-ID v2 (`Rs / Ls / ψf / DT`)** | Không | Chỉ `Rs + DT` | `115 / 14 / 1009 / 20` | *(dùng chung)* | `115 / 15 / 959 / 19` | *(dùng chung)* | **`115 mΩ / 15 µH / 959 µWb / 19‰` (lặp lại 100% 2/2)** |
| **Scope `16 kHz` & Flash NVM Sector 5** | Không | Không | Không | Không | Có | Có | **`512/512` `0` rơi gói (`THETA0`/`STEP`, `1×–8×`), NVM CRC-32 PASS** |

### Các bước nhảy đột phá nhất của `v3.5.0` so với `v3.3.0` và `v3.2.0`:
1. **Giảm `~40–50%` công suất tiêu thụ không tải (`2.47–2.71 W` vs `4.49 W` ở `v3.3` Ortega):** Nhờ kết hợp bù dead-time theo dòng đặt (`DT=12‰`), bù trễ pha số `1.0·ω_e·T_s` chính xác (`delay_comp_en = 1`) và thông số `Ls = 15 µH` / `ψf = 959 µWb` từ Auto-ID v2. Tại `2000 RPM`, dòng nguồn giảm từ `291.7 mA` (`3.50 W`, `v3.3` Ortega) xuống chỉ còn **`123.9–142.0 mA` (`1.48–1.70 W`)**!
2. **`v3.5 SMO` nhảy vọt về độ chính xác bám đặt:** Sai số `MAE` trên biên dạng 6 bậc giảm `3.6×` từ `12.57 RPM` (`v3.3`) xuống **`3.45 RPM`** (độ rung thấp nhất `σ = 25.05 RPM`, vọt lố nhỏ nhất `116 RPM`, tải ISR chỉ `31.7 / 35.2 µs`).
3. **Kỷ lục trần tốc độ mới `10,891.8 ± 12.2 RPM` (`+70.2%` so với 6-Step `6,400 RPM`, `+6.2%` so với `v3.3` `10,257.8 RPM`):** Overmodulation lục giác (`mod_max = 1040`) đẩy điện áp hiệu dụng `|V_dq|` từ `6.19 V` lên **`7.15 V` (`+15.5%`)**, giúp đạt `10,511.1 RPM` ngay cả khi chưa dùng Field Weakening (`FW = 0`), và đạt `10,891.8 RPM` với `FW = 1.5 A` (`0.11%` rung!).
4. **Năng lực chẩn đoán phần cứng thực thời gian thực (`16 kHz` Scope + `8 kHz` STEP Trigger + Zero-Stutter USB Dump + Flash Sector-5 NVM):** Tổng cộng **`17 / 17` lần chụp Scope** (`11` ở TC5 + `1` ở TC6 + `5` ở TC7 = **`8,704 / 8,704` mẫu**) đạt **`0` gói rơi / `0` lần phải gọi `FOC_CAP_GET` sửa lỗi**, không làm giật động cơ (`2,996.3 → 3,000.6 RPM`).

---

## 3. Phân tích chi tiết từng Testcase (`TC1` → `TC9`)

### 3.1. `TC1` — Nhiễu nền IDLE, 0V Silicon Bench, Auto-ID v2 × 2 & Flash Sector-5 NVM v2
- **Nhiễu nền `50 Hz` (`96` khung, `2.0 s`):** `V_bus = 11,998.0 ± 5.68 mV`, `V_DDA = 3,271.0 mV`, nhiễu dòng nền `σ(I_U, I_V, I_W, I_tot) = (34.3, 19.7, 32.3, 53.1) mA`, `σ(KCL) = 41.8 mA`, `CAL_DONE = [1632, 1635, 1635, 1639] mV`.
- **0V Silicon Dry-Run Benchmark (`FOC_PERF,2..5`, `FLASH->ACR = 0x0702`, `0` điện áp lên động cơ):**
  - `IDLE`: `2.2 / 2.3 µs` (`800 Hz`, `0` overruns).
  - `OBSERVER (Ortega + DT + H6-PR + Scope)`: **`27.2 / 28.0 µs`** (`0` overruns `> 40 µs`).
  - `SMO (+ DT + H6-PR + Scope)`: **`31.7 / 31.8 µs`** (`0` overruns `> 40 µs`).
  - `HYBRID (Ortega + SMO + DT + H6-PR + Scope)`: **`37.4 / 39.4 µs`** (`0` overruns `> 40 µs`).
  - Phân tách từng khối (`FOC_PERF,5`): `Ortega = 6.0 µs`, `SMO = 9.5 µs`, `fast_step(HYBRID) = 34.2 µs`, `Scope push = 3.8 µs`.
- **Độ lặp lại Auto-ID v2 (2 lần liên tiếp):**
  - Lần 1: `Rs = 115 mΩ`, `Ls = 15 µH`, `ψf = 959 µWb`, `DT = 19‰`, `flags = 0x07`.
  - Lần 2: `Rs = 115 mΩ`, `Ls = 15 µH`, `ψf = 959 µWb`, `DT = 19‰`, `flags = 0x07` (**độ lệch 0.0% giữa 2 lần đo!**).
- **Kiểm chứng Flash Sector-5 NVM v2 (`0x08020000`, 128 KB, append-only CRC-32):**
  - Lưu ý trung thực: Lúc mới cắm lại cổng COM trước khi chạy benchmark, `FOC_LOAD` trả `ERR,NVM_EMPTY` (do Sector 5 đang trống sau lần xóa/nạp lại firmware trước đó).
  - Sau đó kiểm chứng đầy đủ chu trình: `FOC_SAVE` (`seq=1, slot=0` → `seq=2, slot=1`) → ghi đè RAM bằng `FOC_CFG` sang giá trị giả `250 mΩ, 50 µH, 1400 µWb` → gọi `FOC_LOAD` (`OK,FOC_LOAD,2,1`) → xác nhận `FOC_GET_ID` **khôi phục chính xác 100%** về `115, 15, 959, 19, 07`! Wear-leveling tăng tuần tự `slot 0 → 1 → 2 → 3 → 4` xuyên suốt phiên đo mà không cần xóa sector.

### 3.2. `TC2` — So sánh nội bộ `v3.5` giữa `Ortega`, `SMO`, `HYBRID (H6=700)` và `HYBRID (H6=0)`

![So sánh nội bộ v3.5 Observer và ngân sách ISR](plots/02_v35_observer_ab_6step_profile.png)

| Cấu hình `v3.5.0` (`2200→3200→4200→2600→3600→2000 RPM`) | `MAE` (RPM) | `avg σ_RPM` (RPM) | `Rise 10–90%` (s) | Vọt lố max (RPM) | `P_in` TB (W) | `V_bus` swing (mV) | `ISR` live avg / max (µs) | `DMA` thực (Hz) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **`OBSERVER` (`sensor=1, DT=12, H6=700`)** | `4.63` | `44.37` | `0.159` | `200` | `2.710` | `88` | **`27.7 / 31.5`** (`0` `>40µs`) | `16,008` |
| **`SMO` (`sensor=3, DT=12, H6=700`)** | **`3.45`** | **`25.05`** | `0.156` | **`116`** | `2.602` | `82` | **`31.7 / 35.2`** (`0` `>40µs`) | `16,008` |
| **`HYBRID` (`sensor=4, DT=12, H6=700`)** | `6.48` | `40.23` | **`0.153`** | `171` | `2.527` | **`78`** | `38.9 / 42.9` *(xem chú thích)* | `16,008` |
| **`HYBRID` (`sensor=4, DT=12, H6=0`)** | `4.07` | `51.22` | `0.165` | `172` | **`2.465`** | `99` | **`36.2 / 37.2`** (`0` `>40µs`) | `16,008` |

> **Minh bạch về ngưỡng `ovr(>40 µs)` trên `HYBRID + H6=700`:** Bộ đếm cảnh báo mềm trong `FOC_PERF` đếm các tick `> 40.0 µs` (`3360` chu kỳ CPU), trong khi cửa sổ quét thực tế của ADC (`T_PWM - t_scan`) là **`52.2 µs`** và ngưỡng cắt cứng an toàn FET là `55.0 µs × 8` tick liên tiếp. Do đó ở `HYBRID + H6=700` (`38.9 / 42.9 µs`, vẫn dư **`9.3 µs`** dưới `52.2 µs`), bộ đếm mềm tăng (`144,040`) nhưng tần số DMA thực đo giữ khóa tuyệt đối **`16,008 Hz`** với `0` mẫu bị rơi và `0` lỗi! Khi tắt `H6-PR` (`H6=0`), `HYBRID` chạy `36.2 / 37.2 µs` với **`0` overruns `> 40 µs`**.

### 3.3. `TC3` & `TC4` — Sàn tốc độ thấp (`2000 → 550 RPM`), Đối xứng CW/CCW & Khớp từ thông BEMF

![Sàn tốc độ thấp và đối xứng CW/CCW](plots/03_low_rpm_floor_and_cw_ccw_symmetry.png)

- **Phát hiện vật lý quan trọng tại tốc độ rất thấp không tải (`TC3`):**
  - Với cấu hình mặc định `v3.5` (`DT=12‰, DOB=15 Hz`, không tải `I_tot` chỉ `14–50 mA`), lượng tử hóa dòng của `INA240` (`±25 mA`) bị khuếch đại qua `DT_ff` và bộ quan sát nhiễu tải `DOB = 15 Hz`, khiến `σ_RPM` ở vùng `650–850 RPM` tăng lên `79–108 RPM` (`HYBRID` khóa `100%` tới `739.8 RPM` và `95.4%` tại `622.5 RPM`; `SMO` stall sạch `0x80` tại `550 RPM`).
  - Để kiểm chứng giả thuyết này ngay trên phần cứng thật, bài đo **`HYBRID Low-Noise (DT=0, DOB=0)`** đã được bổ sung: kết quả xác nhận ngay lập tức — khóa **`100.0%` xuống tới `655.5 RPM`**, và tại `850 RPM` độ rung sụt **`6×`** từ `94.1 RPM` xuống chỉ còn **`15.5 RPM`**!
  - **Khuyến nghị vận hành thực tế:** Khi chạy tải nhẹ/không tải dưới `1000 RPM`, nên tắt hoặc giảm `DOB` (`FOC_V4,0,45,900`) và giảm `DT` (`FOC_V5,0,0,1`); khi có tải thật (cánh quạt / cơ cấu), bật lại `DOB=15 Hz` và `DT=12‰` để tăng chống nhiễu tải và làm tròn dòng.
- **Đối xứng hai chiều CW / CCW (`TC4`, `HYBRID`):**
  - `±1500 RPM`: `+1,521.4` vs `-1,522.7 RPM` (lệch **`0.087%`**), công suất `0.808 W` vs `0.732 W`.
  - `±2500 RPM`: `+2,495.9` vs `-2,503.9 RPM` (lệch **`0.320%`**), công suất `2.080 W` vs `2.348 W`.
  - `±3500 RPM`: `+3,497.8` vs `-3,511.4 RPM` (lệch **`0.389%`**), công suất `3.055 W` vs `3.360 W`.
  - `±4500 RPM`: `+4,500.5` vs `-4,505.1 RPM` (lệch **`0.102%`**), công suất `3.935 W` vs `4.119 W`.
- **Kiểm chứng chéo từ thông `ψf` bằng đường đặc tuyến tuyến tính `|V_dq|` vs `ω_e` (`TC4`):**
  - Khớp hồi quy trên toàn bộ 8 điểm CW + CCW cho **`ψf = 914.7 µWb`**, giao điểm **`V_0 = -2.7 mV`**, hệ số xác định **`R² = 0.99973`** — khớp rất sát giữa `v3.2` (`895.1 µWb`, lệch `+2.2%`) và Auto-ID v2 (`959 µWb`, lệch `-4.6%`).

### 3.4. `TC5` — Ma trận Scope `16 kHz` `THETA0` & Trung bình hóa đồng bộ `1× → 4× → 8×`

![Scope 16 kHz A/B sóng hài và SNR](plots/04_scope_16khz_ab_harmonics_and_snr.png)

| Cấu hình chụp (`512/512`, `0` rơi gói) | `A1` (mA) | `A2 (2·f1)` (mA) | `H5+H7 RMS` (mA) | `THD57` (%) | `I_U std` (mA) | `HF (>2.8 kHz)` (mA) | `SNR_HF` (dB) | `ISR` avg/max (µs) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1`: `3000 RPM`, `v3.4 Base (DT=0, H6=0)`, `1×` | `230.2` | `325.3` | `86.4` | `37.51%` | `389.1` | `9.10` | `7.61` | `35.2 / 39.6` |
| `S2`: `3000 RPM`, `v3.4 Base (DT=0, H6=0)`, `4×` | `124.6` | `120.9` | `36.3` | `29.16%` | `217.7` | `4.66` | `8.09` | `34.8 / 41.4` |
| `S3`: `3000 RPM`, `v3.5 DT=12, H6=0`, `1×` | `200.9` | `145.4` | `86.6` | `43.09%` | `366.3` | `11.27` | `4.56` | `36.2 / 40.9` |
| **`S4`: `3000 RPM`, `v3.5 DT=12, H6=0`, `4×`** | `194.7` | `195.7` | **`27.0`** | **`13.86%`** | `261.7` | `4.23` | `12.80` | `35.9 / 42.6` |
| **`S5`: `3000 RPM`, `v3.5 DT=12, H6=0`, `8×`** | `175.4` | `193.8` | **`26.2`** | `14.93%` | **`209.1`** | **`2.77`** | **`15.58`** | `35.8 / 42.3` |
| `S6`: `3000 RPM`, `v3.5 DT=12, H6=350`, `4×` | `145.1` | `340.3` | `31.1` | `21.42%` | `320.1` | `5.28` | `8.32` | `38.9 / 48.3` |
| `S7`: `3000 RPM`, `v3.5 DT=12, H6=700`, `4×` | `199.3` | `281.1` | **`28.8`** | **`14.45%`** | `316.3` | `6.50` | `9.28` | `42.0 / 48.2` |
| `S8`: `2000 RPM`, `v3.4 Base (DT=0, H6=0)`, `1×` | `175.6` | `19.2` | `82.8` | `47.17%` | `216.3` | `7.44` | `7.00` | `35.2 / 39.1` |
| `S9`: `2000 RPM`, `v3.5 DT=12, H6=0`, `1×` | `162.4` | `86.0` | `68.9` | `42.43%` | `240.6` | `8.70` | `4.97` | `36.2 / 40.1` |
| `S10`: `2000 RPM`, `v3.5 DT=12, H6=0`, `4×` | `190.6` | `81.2` | **`48.5`** | **`25.44%`** | **`174.1`** | `3.93` | `13.25` | `36.1 / 42.3` |
| **`S11`: `2000 RPM`, `v3.5 DT=12, H6=0`, `8×`** | `180.7` | `90.0` | `55.1` | `30.49%` | `175.6` | **`2.65`** | **`16.20`** | `36.2 / 42.0` |

- **Đối chiếu trung thực Thực đo phần cứng vs SIL (`2026-12-07_FOC_v3.5_Waveform_and_Scope_Verification`):**
  - **Khớp tốt:** Trung bình hóa đồng bộ `THETA0` trên phần cứng thật đạt mức tăng SNR vượt lý thuyết nhiễu trắng `√8` (`+11.02 dB` ở `3000 RPM` và `+11.23 dB` ở `2000 RPM`, tương đương giảm nền nhiễu HF `3.28–4.07×`, sát mức `+9.0 dB` trong SIL), và `DT=12 (4×)` cắt `THD57` hơn một nửa so với `v3.4 (4×)` (`29.16% → 13.86%`).
  - **Khác biệt vật lý không tải (chỉ xuất hiện trên mạch thật):** Trong SIL (tải giả lập `A1 = 1.67 A`, cầu MOSFET đối xứng lý tưởng), `H6-PR` kéo `THD57` xuống `3.36%`. Trên bo mạch thật ở trạng thái **không tải**, sóng cơ bản chỉ `A1 ≈ 175–200 mA` (`7–8 mV` tại ngõ ra `INA240`), trong khi bất đối xứng thực tế giữa P-MOS (`IRF4905`) và N-MOS (`IRF3205`) sinh ra thành phần bậc chẵn **`2·f1 (~700 Hz)` biên độ `150–340 mA`** (gấp `1–2×` sóng cơ bản!). Do đó, ở chế độ không tải, `DT=12, H6=0` cho tổng `I_U std` thấp nhất (`209.1 mA @ 8×`) và tiết kiệm `~6 µs` ISR; còn `H6-PR` (`H6=700`) sẽ phát huy toàn bộ hiệu quả triệt bậc 5/7 (`THD57 → ~3–5%`) khi động cơ mang tải thật `I_q ≥ 1–3 A`.

### 3.5. `TC6` & `TC7` — Chụp đáp ứng động `8 kHz` (`SCOPE_TRIG_STEP`) & Stress Test `5×` Zero-Stutter

![Đáp ứng động 8 kHz STEP Trigger và Stress 5x Zero-Stutter](plots/05_dynamic_step_8khz_and_zero_stutter.png)

- **TC6 (`3000 → 4200 RPM`, `decim=2`, `trig=2=STEP`, `8,000 Hz`, `64.0 ms`):**
  - Bộ kích phần cứng `esc_foc_scope_notify_step()` kích chụp đúng tức thời điểm lệnh `FOC_RPM,4200,0,4` vào `ctrl_thread`, ghi trọn `512/512` mẫu (`0` rơi gói).
  - Trong đúng `64.0 ms`, tốc độ tăng tuyến tính từ `2,961.3 → 3,328.4 RPM` (`ΔRPM = +367.1 RPM` ⇒ gia tốc thực đo **`5,736 RPM/s`**, trùng khớp với bộ giới hạn gia tốc đặt **`6,000 RPM/s`** trong sai số `4.4%`!).
  - Dòng mô-men `I_q` vọt êm lên đỉnh `949 mA`, `V_bus` dao động hẹp trong `11.849–12.249 V`.
- **TC7 (`5×` chụp & USB dump `16 kHz` liên tiếp @ `3000 RPM HYBRID`):**
  - Thu đủ **`2,560 / 2,560` mẫu** (`5 × 512`, `0` lần phải gọi `FOC_CAP_GET`, mỗi lần chụp + truyền USB chỉ mất `829–836 ms`).
  - Tốc độ trung bình trước dump **`2,996.3 ± 40.8 RPM`** vs trong 5 cửa sổ dump **`3,000.6 ± 45.8 RPM`** vs sau dump **`2,998.5 RPM`** — **hoàn toàn không giật động cơ**, nhờ kiến trúc `0 irq_lock()` + backpressure TX của `telem_thread`.
  - Tải ISR trong toàn bộ 5 lần dump giữ phẳng `35.8–36.4 µs` trung bình, đỉnh `40.4–40.5 µs` (`16,005–16,011 Hz`).

### 3.6. `TC8` & `TC9` — Bus-Pumping OVP, Passive Flying-Start & Trần tốc độ Overmodulation + Field Weakening

![Bus-Pumping OVP, Passive Flying-Start và Trần OVM + FW](plots/06_bus_pumping_flying_start_and_high_rpm.png)

- **TC8A — Bảo vệ bơm áp ngược trên Adapter 12V (`5000 → 2500 RPM HYBRID`):**
  - Điện áp bus giữ phẳng **`11,945 – 11,997 mV`** (**`swing = 52 mV`**), tốc độ hạ êm về `2,500.5 RPM`, `0` lỗi — so với `v3.2` không bảo vệ bị sập hiccup xuống `9.713 V` (`swing = 2,300 mV`), cải thiện **`44.2×`**.
- **TC8B — Passive Flying-Start (`HYBRID`):**
  - **CW (`3500 RPM` → thả trớn `0.30 s` → lệnh `3000 RPM`):** Bắt trực tiếp `[0, 8, 5]` trong **`44.3 ms`**, dòng nguồn đỉnh chỉ `425 mA`, khóa chuẩn `2,994.8 RPM`, `0` lỗi.
  - **CCW (`-3500 RPM` → thả trớn `0.15 s` → lệnh `-3000 RPM`):** Bắt trực tiếp `[0, 8, 5]` trong **`64.6 ms`**, dòng nguồn đỉnh chỉ `400 mA`, khóa chuẩn `-3,006.8 RPM`, `0` lỗi.
  - **CCW thả trớn dài (`0.30 s`) & Đứng yên (`0 RPM`):** Do rotor không tải quán tính nhỏ (`J ≈ 4.5 µkg·m²`) tụt tốc nhanh khi thả trớn lâu ở chiều CCW, cả hai kịch bản tự chuyển mượt về chu trình khởi động mềm `[0, 8, 2, 3, 5]` (`ALIGN → I-f → CLOSED_RPM`, `~1.06 s`, `I_tot ≤ 450 mA`, `0` lỗi).
- **TC9 — Trần tốc độ `Overmodulation 104%` + `Field Weakening` & Biên bảo vệ `OCP_PHASE`:**
  - `Linear SVPWM (mod_max=900, FW=0)`: **`9,810.2 ± 13.2 RPM`**, `|V_dq| = 6,192.9 mV`, `I_d = -1,646 mA`, `I_q = 819 mA`, `P_in = 12.29 W`.
  - `Overmodulation (mod_max=1040, FW=0)`: **`10,511.1 ± 9.6 RPM` (`+7.14%`, độ rung `0.09%`!)**, `|V_dq| = 7,151.6 mV` (`+15.5%`), `I_d = -2,379 mA`, `I_q = 1,626 mA`, `P_in = 18.58 W`, `DMA = 16,007 Hz`.
  - `Overmodulation + FW 1.5 A (mod_max=1040, FW=1500 mA)`: **`10,891.8 ± 12.2 RPM` (`+11.03%` so với Linear SVPWM, `+3.62%` so với OVM-only)**, `|V_dq| = 7,129.0 mV`, `I_d = -3,985 mA`, `I_q = 2,528 mA`, `P_in = 20.23 W`, `DMA = 16,008 Hz` (lặp lại ở bài bổ sung: `10,814.0 RPM, 20.73 W`).
  - **Giới hạn bảo vệ thực tế đã xác minh:** Khi cộng thêm `FW = 2.5 A` **đồng thời** với `Overmodulation 104%` ở `10,892 RPM`, tổng dòng đỉnh pha (cơ bản `~4.7 A` + sóng hài lục giác OVM) vượt ngưỡng `10 A` `OCP_PHASE` và firmware **cắt 6 MOSFET an toàn tức thời (`fault_mask = 0x02`)** với `V_bus = 12,075 mV`, không hư hại phần cứng.
  - **Ghi nhận cải tiến nhỏ cho phiên bản kế tiếp (`v3.5.1` / `v3.6`):** Khi thoát `OCP_PHASE`, `esc_foc_stop()` hiện giữ lại giá trị `foc->i_d` / `foc->i_q` cuối cùng trong telemetry lúc `IDLE` và `FLYING_START` (`MOE=0`) cho tới khi vào `ALIGN`/`CLOSED`; nên gán `foc->i_d = 0; foc->i_q = 0;` trong `esc_foc_stop()` để GUI/script giám sát không đọc nhầm giá trị cũ từ sự cố trước.

---

## 4. Cấu trúc thư mục dữ liệu

```
2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/
├── README.md                                        # Báo cáo kỹ thuật tổng hợp & so sánh 4 thế hệ
├── benchmark_summary.json                           # Toàn bộ chỉ số định lượng JSON (TC1–TC9 + bổ sung)
├── plots/                                           # 6 biểu đồ 180 DPI đã kiểm tra trực quan
│   ├── 01_4gen_evolution_comparison.png
│   ├── 02_v35_observer_ab_6step_profile.png
│   ├── 03_low_rpm_floor_and_cw_ccw_symmetry.png
│   ├── 04_scope_16khz_ab_harmonics_and_snr.png
│   ├── 05_dynamic_step_8khz_and_zero_stutter.png
│   └── 06_bus_pumping_flying_start_and_high_rpm.png
├── raw/                                             # 49 tệp CSV dữ liệu thô (50 Hz TEL/FOC & 16/8 kHz Scope)
│   ├── tc1_idle_tel.csv, tc1_ident_run{1,2}_{tel,foc}.csv
│   ├── tc2_{observer,smo,hybrid}_v35_h6_{700,0}_{tel,foc}.csv
│   ├── tc3_lowrpm_{observer,smo,hybrid,hybrid_lownoise_dt0_dob0}_{tel,foc}.csv
│   ├── tc4_{cw,ccw}_{tel,foc}.csv
│   ├── tc5_S{1..11}_*.csv                           # 11 tệp Scope 16 kHz (512 mẫu/tệp)
│   ├── tc6_step_3000_to_4200_8khz.csv               # Scope 8 kHz STEP trigger (512 mẫu)
│   ├── tc7_stutter_50hz_{tel,foc}.csv
│   ├── tc8a_bus_pumping_{tel,foc}.csv, tc8b_{flying_start,ccw_0p15s}_{tel,foc}.csv
│   └── tc9_high_rpm_ovm_fw_{tel,foc}.csv, tc9b_safe_ovm_fw15_exit_{tel,foc}.csv
└── scripts/                                         # Mã nguồn Python tự động đo & vẽ đồ thị (tái lập 100%)
    ├── run_comprehensive_v35_benchmark.py
    ├── run_v35_supplement_verify.py
    └── plot_comprehensive_v35_comparison.py
```

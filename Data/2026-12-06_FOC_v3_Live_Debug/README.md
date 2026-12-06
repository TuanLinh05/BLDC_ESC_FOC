# Chẩn đoán thực nghiệm FOC v3.0 trên phần cứng `ESC_BTL_01122026` (`COM23`, 2026-12-06)

## 1. Triệu chứng ban đầu
Khi chạy `v3.0.0-foc-f401` trên PyQt6 GUI (Tab 6 FOC), mạch liên tục ngắt **`FAULT: OCP_PHASE`** kèm xung tụt áp bus (`V_bus`: `12.02 V → 10.77–11.00 V`), dòng nạp tụ `I_Total = +5.7..+8.2 A` và sai lệch cảm biến tức thời (`I_V = -17.9 A`, `I_W = -13.5 A`).

## 2. Kết quả cô lập nguyên nhân gốc trên phần cứng thật (`COM23`)

### 2.1. Thí nghiệm `FOC_IDENT` (1.5 A DC trục d — soft ramp 80 ms)
- **Kết quả:** Chạy sạch **0 lỗi**, `Id` ổn định ở `1508 mA`, `Iq = +3 mA`, `Vd = +250 mV`, `V_bus = 11.95 V`.
- **Xác nhận:** Chiều đo `INA240`, cực tính `TIM1`, vòng dòng d-q 20 kHz trên DMA ISR hoàn toàn đúng chiều.
- **Điện trở pha thực đo (gồm FET + shunt + dây):** $R_s = 0.250\,\text{V} / 1.50\,\text{A} \approx 0.167\,\Omega/\text{pha}$.

### 2.2. Thí nghiệm quét Dead-Time phần cứng (`PWM,ALL,500` — 0 V chênh lệch giữa 3 pha)
So sánh chạy từng pha đơn lẻ (`U`, `V`, `W`: `I_Total = -14..+22 mA`) với chạy đồng bộ 3 pha bù (`ALL`):

| Tần số PWM | Dead-Time (ns) | `I_Total` TB (mA) | `I_Total` đỉnh (mA) | `V_bus` min (mV) | Đánh giá |
|---:|---:|---:|---:|---:|---|
| 20 kHz | 600 | +732 | **+2,850** | **11,635** | Trùng dẫn nặng |
| 20 kHz | **1,000** *(v3.0.0)* | **+408** | +475 | 11,971 | **Trùng dẫn nền (~4.9 W)** |
| 20 kHz | 1,500 | +421 | +550 | 11,982 | Còn trùng dẫn |
| 20 kHz | 2,000 | +333 | +450 | 11,982 | Còn trùng dẫn |
| 20 kHz | 2,200 | +246 | +300 | 11,992 | Bắt đầu giảm |
| 20 kHz | 2,400 | +233 | +275 | 11,997 | Đang vào gối cắt |
| 20 kHz | 2,600 | +21 | +125 | 12,007 | Sạch |
| 20 kHz | 2,800 | +62 | +75 | 12,013 | Sạch |
| 20 kHz | **3,000** | **+12** | +75 | **12,002** | **Sạch hoàn toàn** |
| 16 kHz | 1,500 | +339 | +375 | 11,987 | Còn trùng dẫn |
| 16 kHz | 2,000 | +312 | +425 | 11,982 | Còn trùng dẫn |
| 16 kHz | 2,400 | +183 | +275 | 12,013 | Gối cắt |
| 16 kHz | **2,800** | **0** | +75 | **12,013** | **Sạch hoàn toàn** |
| 16 kHz | **3,000** | **+42** | +175 | **12,013** | **Sạch hoàn toàn** |

### 2.3. 4 Nguyên nhân gốc & Bản vá trong `v3.1.0-foc-f401`
1. **Dead-time `1000 ns` quá nhỏ cho chế độ PWM bù 3 pha trên mạch `IRF4905/IRF3205 + TC4428A`** *(gối triệt trùng dẫn thực đo = `2600–2800 ns`)*: Khi dòng pha vượt `~2.2–2.5 A` (phục hồi ngược diode thân FET), trùng dẫn bùng phát làm tụt `12V_MBUS` tới `10.77 V` và gây nhiễu đất `INA240` → `OCP_PHASE`. *(Bản 6-step v2.4 không bị vì không chạy PWM bù!)*
   - **Sửa:** Nâng `ESC_PWM_DEFAULT_DT_NS = 3000 ns` (`DTG = 0xC0` = `3048 ns` thực) và chạy FOC Center-Aligned ở **`16.000 kHz`** (`ARR = 2625`, `dt = 62.5 µs`, tỷ lệ dead-time chỉ `4.88%`, giảm tổn hao chuyển mạch 20%, tăng dư địa CPU cho ISR lên `52.2 µs`).
2. **Bù dead-time vòng hở (`deadtime_frac = 0.020`, `i_thresh = 0.25 A`) tạo điện trở âm `-0.96 Ω`** (gấp ~6× $R_s = 0.167\,\Omega$), làm ngay cả `FOC_OPEN,1,600,0` (`1 mV`) tự khóa vào dòng DC `±350 mA`:
   - **Sửa:** Mặc định `deadtime_frac = 0.0f` (vòng dòng PI 16 kHz tự bù méo dead-time an toàn không hồi tiếp dương).
3. **Race điều kiện `LL_TIM_GetDirection == UP` ở `CCR4 = 1990 / 2100` (`1.31 µs`):** làm bỏ sót ~4.5% chu kỳ lấy mẫu FOC (`343°` thay vì `360°` mỗi `20 ms`):
   - **Sửa:** Bỏ kiểm tra `DIR` thừa vì `LL_TIM_COUNTERMODE_CENTER_UP` đã phần cứng chỉ kích `CC4IF` khi đếm lên; đặt `CCR4 = 2480 / 2625` (`1.73 µs` trước đỉnh, căn giữa `5.14 µs` quét dòng trong vector `(0,0,0)`).
4. **Sốc bước dòng cứng ở `FOC_ALIGN` (`0 → 2.0 A` trong 1 tick) & `FOC_OPEN` nhảy thẳng `0 → 3000 eRPM`:**
   - **Sửa:** Dùng `Rs = 0.167 Ω` đo thực tế, `curr_bw = 250 Hz`, soft-ramp `80 ms` cho `ALIGN` (`1.5 A`), `IF_RAMP` (`1.8 A`) và `OPEN_VQ` (`80 ms` áp + `400 ms` tần số), khóa biên duty `[6%, 94%]`.

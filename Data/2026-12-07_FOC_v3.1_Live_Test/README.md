# Báo cáo chẩn đoán FOC v3.1.0 trên `COM23` (2026-12-07) — Cô lập lỗi phần cứng Pha W (`Q5/Q6/U7`)

## 1. Xác nhận các sửa đổi phần mềm `v3.1.0-foc-f401`
- `INFO` báo đúng `3.1.0-foc-f401`, `CAL_ZERO = [1636, 1637, 1636, 1641] mV`.
- `FOC_OPEN,1,600,0` (`1 mV`, `16 kHz`, `3000 ns` dead-time): không còn tự kích DC do dead-time comp, tốc độ góc chuẩn `16.000 kHz` (0 nhịp bị rớt), `V_bus = 12.00–12.02 V`.
- `FOC_OPEN` `200 / 400 / 600 / 800 mV` @ `1200 eRPM`: chạy êm hoàn toàn, `V_bus = 12.00–12.04 V`, `I_Total <= 325 mA`, 0 lỗi (dòng pha `<= 0.72 A`).

## 2. Phép thử đảo chiều 180° (`CW` vs `CCW`, `FOC_OPEN 1000 mV, 1200 eRPM`) — Chụp X-quang 6 chiều dòng
Khi tăng `Vq = 1000 mV` (`I_phase ≈ ±2.1 A`), xung sụt áp bus (`V_bus = 10.31–10.98 V`, `I_Total = +5..+12 A`) **dịch chuyển đúng 180° theo chiều quay**, chứng minh **100% nguyên nhân nằm ở phần cứng 1 nhánh pha vật lý**, không phải góc phần mềm:

| Chiều dòng 3 pha | Mẫu đo thực tế (`CCW 1000 mV`) | `V_bus` (mV) | `I_Total` (mA) | Trạng thái |
|---|---|---:|---:|---|
| `U+ → V-` (`HI_U / LO_V`) | `theta=47°`: `I_U=+2150, I_V=-2050, I_W=+325` | 12,033 | +400 | **SẠCH** |
| `U+ → W-` (`HI_U / LO_W`, trước đỉnh) | `theta=113°`: `I_U=+1850, I_V=+375, I_W=-1800` | 12,121 | +250 | Sạch ở biên, nổ khi vào đỉnh `I_W < -1.5A` |
| `V+ → U-` (`HI_V / LO_U`) | `theta=243°`: `I_U=-2150, I_V=+2050, I_W=+450` | 12,018 | +350 | **SẠCH** |
| `W+ → U-` (`HI_W / LO_U`) | `theta=309°`: `I_U=-1975, I_V=-25, I_W=+2050` | 12,007 | +325 | **SẠCH** |
| `W+ → V-` (`HI_W / LO_V`) | `theta=327°`: `I_U=-400, I_V=-1025, I_W=+1700` | 12,023 | +275 | **SẠCH** |
| **`I_W < -1.0 A` (`V+ → W-` ở CCW `160–187°`, `U+/V+ → W-` ở CW `292°–24°`, và `FOC_IDENT`)** | `I_W = -1550..-1700 mA` (âm, đi từ motor vào cầu W) | **10,308–10,979** | **+4,950..+12,000** | **NỔ 6/6 VÒNG (`V_W` vọt `2.9V → 3.9–5.5V`, `I_V` nhiễu `-19..-22A` → `OCP_PHASE`)** |

## 3. Cơ chế vật lý & Hạng mục cần kiểm tra trên PCB Pha W (`Q5, Q6, U7, R20, R22, D5, D6, R19, R25, C13, C14`)
- 5/6 chiều dòng (`U+`, `U-`, `V+`, `V-`, `W+`) hoạt động hoàn toàn sạch ở `±2.15 A`, `V_bus = 12.02 V`.
- Duy nhất khi **`I_W < -1.0 A` (dòng từ cuộn W đi vào cầu W)** — tức là diode thân của **`Q5` (`IRF4905` P-FET pha W)** đang dẫn trong dead-time rồi **`Q6` (`IRF3205` N-FET pha W)** đóng cứng kéo `MOTOR_W` từ `+12.7 V → 0 V` — thì `Q5` bị kích mở ký sinh (Miller `dv/dt` turn-on) hoặc không xả được cực Gate kịp, gây ngắn mạch `12V_MBUS → Q5 → Q6 → MGND` làm `V_W` vọt lên `4–5.5 V`, tụt `12V_MBUS` xuống `10.3 V`, và nhiễu `MGND` vào `INA240` khiến firmware ngắt `OCP_PHASE` bảo vệ mạch.

### Checklist đo nguội bằng đồng hồ vạn năng (NGẮT NGUỒN 12V & USB TRƯỚC KHI ĐO)
So sánh trực tiếp **Pha W** với **Pha U** (đang chạy chuẩn):
1. **Kiểm tra chiều hàn & thông mạch `D5` (`SS34` song song `R20` cực Gate `Q5`) và `D6` (`SS34` song song `R22` cực Gate `Q6`):**
   - Dùng thang đo diode so sánh 2 chiều giữa `U7.7 ↔ Q5.Gate` (Pha W) với `U2.7 ↔ Q1.Gate` (Pha U), và `U7.5 ↔ Q6.Gate` với `U2.5 ↔ Q2.Gate`.
   - Nếu `D5` bị hàn ngược, hở chân, hoặc đứt → `U7` không kẹp nhanh cực Gate `Q5` lên `12V` khi `Q6` đóng → Miller turn-on ngay lập tức!
   - Nếu `D6` bị hàn ngược → `Q6` đóng không qua trở `10 Ω` (`dv/dt` quá lớn gây Miller turn-on lên `Q5`)!
2. **Kiểm tra đúng trị số điện trở Gate `R20` (`10 Ω`), `R22` (`10 Ω`), `R19` (`10 kΩ`), `R25` (`10 kΩ`)** — tránh nhầm `10 kΩ` / `100 Ω` hoặc mối hàn lạnh.
3. **Kiểm tra tụ lọc nguồn driver `U7` (`C13 = 1 µF`, `C14 = 0.1 µF`, chân `U7.6 = 12V_MBUS`, chân `U7.3 = MGND`):** Nếu `C13/C14` hở chân hoặc `U7.6/U7.3` hàn lạnh, dòng xả Gate khi khóa `Q5` làm sụt nguồn cục bộ của `U7`.
4. **Kiểm tra `Q5` (`IRF4905`) & `Q6` (`IRF3205`):** Đo thang diode D-S và trở G-S/G-D xem `Q5` hoặc `Q6` có bị suy giảm/rò mối nối không (lưu ý: `Q1..Q6` có chung tản nhiệt không? Nếu dùng chung tản nhiệt mà quên lót cách điện mica/silicone thì Drain sẽ chạm nhau, nhưng ở đây test tĩnh riêng từng pha vẫn tách biệt nên không chạm tản nhiệt).
5. **Kiểm tra thêm `C17` trên chân chia áp `U_U` (chỉ ảnh hưởng độ gợn `V_U`, không gây `OCP_PHASE`):** `U_U` đang có độ gợn nhỏ hơn 10× so với `U_V/U_W` (có khả năng `C17` đang hàn nhầm `0.1 µF` thay vì `0.01 µF`).

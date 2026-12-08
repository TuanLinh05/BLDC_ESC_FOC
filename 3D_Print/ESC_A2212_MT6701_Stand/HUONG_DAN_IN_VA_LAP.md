# Hướng Dẫn In 3D & Lắp Ráp — Gá Đỡ Board ESC (`150×200 mm`) + Động Cơ A2212 + Cảm Biến MT6701

## 1. Tổng quan thiết kế & kiểm chứng kỹ thuật

Thiết kế dạng mô-đun bắt vít (**0 g support, không brim, 100% đặt phẳng trên bàn Bambu Lab A1**), đã kiểm tra tự động `0,00 mm³` va chạm BRep 3D trên toàn bộ cụm in + phần cứng thật và slice thành công trên **Bambu Studio `02.08.02.60`** (`return_code = 0`).

- **Tầng dưới — Gá board ESC (`150 × 200 × 1,6 mm`)**:
  - Nâng mặt đáy board lên đúng **`Z = 50,0 mm` (`5 cm`)** khỏi mặt bàn; khoảng trống giữa 2 thanh giằng dài `160 mm` mở thoáng hoàn toàn `50 mm` cho MCU/header/cáp ST-Link mặt dưới.
  - Rãnh trượt rộng lòng `150,8 mm` (`+0,4 mm/bên`), khe cao `2,3 mm` (`1,6 + 0,7 mm`), giữ chặt **`136 mm`** phía sau kèm vách chặn cuối hành trình (`Y = +100,4 mm`) và **chốt cài chống tuột (`07`)** phía trước bên trái.
  - **`65 mm` phía cửa nhét trước (`Y < -35 mm`) hạ thấp thành ngoài ngang mặt PCB (`Z = 51,6 mm`) và bỏ gờ trên** → né thoáng tuyệt đối **3 tụ hóa đen lớn** ở góc phải board và dây nguồn DC.
- **Tầng trên — Cách ly nhiễu từ (EMI) cho cụm A2212 + MT6701**:
  - Đẩy toàn bộ cụm động cơ **A2212/13T 1000KV** + cảm biến **MT6701** lên tầng trên, tạo khoảng cách đứng **`81,4 mm`** từ mặt trên board ESC (`Z = 51,6 mm`) tới đáy khay MT6701 (`Z = 133,0 mm`) và **`90,7 mm`** tới đỉnh chip IC MT6701 (`Z = 142,3 mm`).
  - Vị trí trục motor đặt tại `(X = 0, Y = +25 mm)` sao cho **3 dây pha đen đã hàn sẵn trên board ESC** vẫn đi thẳng lên tới motor thoải mái mà không cần nối dây.
  - Bố trí **2 tuyến khe luồn dây tách biệt trái/phải (`> 160 mm`)**: dây công suất 3 pha đi dọc **Trụ Phải (`+X`)**, dây tín hiệu I2C/SPI của MT6701 đi dọc **Trụ Trái (`-X`)** xuống thẳng vùng MCU.
- **Chuỗi kích thước Z cụm A2212 + Nam châm (`4,6 mm`) + MT6701**:
  - Mặt tựa đáy vàng động cơ A2212 (`Z = 148,0 mm`, 4 lỗ M3 chữ thập **`16 × 19 mm`**): tấm gá `05` dày `6,0 mm` (`Z = 142,0..148,0 mm`), khoét bậc âm mặt dưới sâu `3,0 mm` cho 4 vít **`M3×6`** nằm phẳng hoàn toàn trong tấm, phần ren ăn vào đáy vàng đúng **`3,0 mm`** an toàn không chạm cuộn đồng.
  - Đáy nam châm: `148,0 - 4,6 = 143,4 mm` (lỗ tâm `Ø8,8 mm` phía trên / `Ø9,2 mm` phía dưới thoáng cho phe cài + nam châm + IC SOP-8).
  - Khay **MT6701 (`06`)** tái sử dụng đúng chuẩn **`23 × 23 mm`** (`hốc định tâm 23,54 × 23,54 mm`, 4 lỗ M2 **`18,0 × 18,0 mm`**, cửa chữ thập đáy thoáng cho rào chân Dupont cắm thẳng xuống) của bộ `Antenna_V7`:
    - Đáy PCB: `Z = 139,0 mm` → Mặt trên PCB: `Z = 140,6 mm` → Đỉnh chip SOP-8 (`1,7 mm`): **`Z = 142,3 mm`**.
    - **Khe hở từ danh nghĩa (`Air Gap`)**: `143,4 - 142,3 = ` **`1,10 mm`** (đúng điểm ngọt `1,0 mm` trong dải làm việc `0,5..2,0 mm` của MT6701).
    - Kèm sẵn bộ đệm tinh chỉnh khe từ **`+0,5 mm` (`08`)** và **`+1,0 mm` (`09`)** đặt giữa 4 tai M3 của khay `06` và mặt dưới tấm `05` (tháo lắp/chêm chỉnh trực tiếp từ phía trên mà không cần tháo động cơ!).

---

## 2. Hai bàn in 3MF sẵn cho Bambu Lab A1 (PETG / PLA, vòi 0,4 mm)

Mở trực tiếp 2 file `.3mf` trong thư mục `3MF_A1_PETG_0p4/` bằng **Bambu Studio** (đã cấu hình sẵn: `0,20 mm` lớp in, `4` tường Arachne, `25%` Gyroid, tấm motor & khay MT6701 gia cường `5` tường, `0 g` support, `no brim`):

| Bàn in | File `.3mf` | Chi tiết trên bàn | Thời gian in (Bambu CLI) | Nhựa PETG |
|---|---|---|---:|---:|
| **Bàn 1** | `3MF_A1_PETG_0p4/Plate_01_Khung_De_Ray_Va_Tam_Motor_A1_PETG_0p4.3mf` | `01` Ray trái, `02` Ray phải, `05` Tấm gá motor A2212, `2 × 03` Thanh giằng đáy | **`7,18 giờ`** (`431 phút`) | **`194,8 g`** |
| **Bàn 2** | `3MF_A1_PETG_0p4/Plate_02_Tru_Tang_Tren_Khay_MT6701_Va_Phu_Kien_A1_PETG_0p4.3mf` | `2 × 04` Trụ A tầng trên (giống hệt nhau), `06` Khay MT6701, `07` Chốt chặn board, `4 × 08`, `4 × 09`, `4 × 10`, `4 × 11` | **`4,24 giờ`** (`254 phút`) | **`102,7 g`** |
| **Tổng** | — | **25 chi tiết in (11 mã STL), 0 g Support** | **`11,42 giờ`** | **`297,5 g`** |

> **Lưu ý khi dùng nhựa PLA**: Chỉ cần đổi loại filament trong Bambu Studio sang `Bambu PLA Basic @BBL A1` (hoặc `Generic PLA`), giữ nguyên toàn bộ vị trí, hướng đặt, `4` tường, `25%` gyroid và `0` support.

---

## 3. Danh sách ốc vít cần chuẩn bị (tận dụng chuẩn ốc bộ `Antenna_V7`)

| Hạng mục | Quy cách | Số lượng | Ghi chú lắp |
|---|---|---:|---|
| Bu lông khung + trụ + tấm motor + khay MT6701 | **`M3×16`** DIN912 (hoặc `M3×12` cho riêng khay `06`) | **18 con** | `4` thanh giằng + `6` trụ A + `4` tấm motor + `4` khay MT6701 |
| Đai ốc lục giác M3 | **M3** (`s = 5,5 mm, m = 2,4 mm`) | **18 cái** | Nạp sẵn vào các khe/hốc chống xoay có sẵn trên chi tiết in |
| Vít bắt động cơ A2212 lên tấm `05` | **`M3×6`** (thường có sẵn trong bịch phụ kiện A2212) | **4 con** | Ăn ren đúng `3,0 mm` vào đáy vàng. *(Nếu chỉ có `M3×8`, lót thêm `4 × 10_Vong_Dem_Motor_M3_2mm` + chêm `4 × 09_Dem_MT6701_1p0mm` cho khay MT6701)* |
| Vít bắt mạch MT6701 (`23×23 mm`) lên khay `06` | **`M2×10`** hoặc **`M2×12`** | **4 con** | Lót thêm `4 × 11_Vong_Dem_Cach_Dien_M2` dưới đầu vít để tránh chạm mạch SMD |
| Đai ốc lục giác M2 | **M2 đồng thau** (`s = 4,0 mm, m = 1,6 mm`) | **4 cái** | Nạp ngang từ 2 mặt trước/sau của khay `06` |

---

## 4. Thứ tự lắp ráp chuẩn (10 phút)

1. **Lắp khung đáy (`01` + `02` + `2 × 03`)**:
   - Đút 2 thanh giằng `03` vào 2 hốc âm mặt trong của `01_Khung_Ray_Trai` và `02_Khung_Ray_Phai` (mặt khe đai ốc M3 của thanh `03` hướng lên trên).
   - Thả 4 đai ốc M3 vào 4 khe trên đầu thanh `03` rồi xỏ **`4 × M3×16`** từ mặt ngoài 2 thanh ray siết chặt → tự định vị lòng ray chính xác `150,8 mm`.
2. **Gắn 2 trụ A tầng trên (`2 × 04`)**:
   - Nạp sẵn **6 đai ốc M3** vào 6 hốc lục giác mặt trong của ray `01` và `02` (vùng 3 lỗ tam giác giữa).
   - Đặt 2 trụ `04` (trái/phải giống hệt nhau, mặt bệ đỡ trên quay vào trong, đáy trụ đặt phẳng sát mặt bàn cùng đáy ray) và siết **`6 × M3×16`** từ mặt ngoài trụ vào.
   - Nạp sẵn **4 đai ốc M3** vào 4 khe ngang mặt trong đỉnh 2 trụ `04`.
3. **Lắp động cơ A2212 lên tấm `05` (làm ngoài bàn trước khi đặt lên trụ!)**:
   - Đặt đáy vàng A2212 phẳng lên **mặt trên phẳng** của tấm `05_Tam_Ga_Motor_A2212` (mặt có gân tăng cứng hướng xuống dưới), xoay bó 3 dây pha hướng sang phải (`+X` về phía lỗ luồn dây).
   - Xỏ **`4 × M3×6`** từ dưới lỗ bậc của tấm `05` lên siết vừa tay (vặn thử tay trước để chắc chắn vít không chạm cuộn đồng bên trong motor).
4. **Gắn mạch MT6701 lên khay `06` và bắt vào dưới tấm `05`**:
   - Nạp **4 đai ốc đồng M2** từ mặt trước/sau vào 4 khe trên khay `06`, nạp **4 đai ốc M3** vào 4 khe ở 4 tai góc trái/phải của khay `06`.
   - Đặt board **MT6701 (`23×23 mm`, mặt chip SOP-8 quay LÊN TRÊN, rào chân Dupont quay xuống dưới qua cửa chữ thập)** vào hốc 4 góc của khay `06`, bắt **`4 × M2×10` (kèm 4 đệm cách điện `11`)**.
   - Áp khay `06` lên mặt dưới tấm `05`, xỏ **`4 × M3×12` (hoặc `M3×16`)** từ mặt trên tấm `05` xuống siết chặt (4 ốc nằm hoàn toàn ngoài chuông motor nên dùng lục giác vặn rất dễ!).
   - *Kiểm tra nhanh*: Nhìn nghiêng qua khe hở giữa đáy nam châm và chip SOP-8 MT6701 đảm bảo khe thoáng **`~1,1 mm`** không cọ quẹt khi quay tay trục motor. Nếu muốn nới khe lên `1,6 mm` hoặc `2,1 mm`, chỉ cần nới 4 ốc M3 từ trên xuống và chêm thêm bộ đệm `08` (`0,5 mm`) hoặc `09` (`1,0 mm`).
5. **Đặt cụm tầng trên (`05 + A2212 + MT6701`) lên đỉnh 2 trụ `04`**:
   - Đặt tấm `05` lên đỉnh 2 trụ `04` và siết **`4 × M3×16`** từ trên xuống.
6. **Đút board ESC (`150×200 mm`) & đi dây chống nhiễu**:
   - Đặt board ESC sao cho **mặt có 3 tụ hóa đen & MOSFET hướng LÊN TRÊN**, mặt MCU hướng xuống gầm `50 mm`.
   - Đưa **cạnh ngắn `150 mm` phía không có tụ (phía dây motor)** trượt từ cửa trước (`-Y`) vào 2 khe ray cho tới khi chạm vách chặn phía sau → **3 tụ hóa đen** nằm gọn trong khu vực mở thoáng `65 mm` phía trước.
   - Cắm chốt **`07_Chot_Chan_Board`** vào lỗ vuông đầu trước ray trái để khóa chống trượt.
   - Luồn bó **3 dây pha motor** theo khe bên **Phải (`+X`)** dọc trụ phải; luồn bó **dây tín hiệu MT6701** theo khe bên **Trái (`-X`)** dọc trụ trái xuống MCU dưới gầm board.

---

## 5. Bàn 3 (MỚI): Bộ Kim Chỉ Góc Cân Bằng Động + Vành Thước Đo Góc `360°` (Gắn thẳng lên gá đã in!)

Mở trực tiếp **[`3MF_A1_PETG_0p4/Plate_03_Bo_Kim_Va_Thuoc_Do_Goc_360_A1_PETG_0p4.3mf`](3MF_A1_PETG_0p4/Plate_03_Bo_Kim_Va_Thuoc_Do_Goc_360_A1_PETG_0p4.3mf)** (**`73,7 phút` / `1,23 giờ`**, **`17,3 g` PETG**, lớp mịn `0,12 mm`, đặc `100%` để đảm bảo phân bố khối lượng cân bằng động chuẩn xác, **`0 g` support**, không brim):

- **3 kim chỉ góc cân bằng động cho trục `Ø3,17 mm` (`CoM < 0,004 mm`, đầu mũi tên nhọn `0°` ↔ đuôi tròn đối trọng `180°` không bao giờ nhầm chiều)**:
  - `12a_Kim_Chi_Goc_Chat_D3p22_1cham` (**1 chấm trên đuôi**): lỗ `Ø3,22 mm` (ép chặt).
  - `12b_Kim_Chi_Goc_Chuan_D3p30` (**0 chấm**): lỗ `Ø3,30 mm` (ép chuẩn bằng tay).
  - `12c_Kim_Chi_Goc_Thoang_D3p38_2cham` (**2 chấm**): lỗ `Ø3,38 mm` (thoáng nhẹ).
- **Vành thước đo góc `360°` (`13_Vanh_Thuoc_Do_Goc_360`) + `4 ×` Chân đỡ bắt vít (`14_Chan_Do_Thuoc_Goc`)**:
  - Vạch nổi `0,60 mm` chia độ mỗi **`10°`**, vạch dài mỗi **`30°`**, vạch đậm + số nổi **`0`, `90`, `180`, `270`** (có thể quẹt nhẹ bút lông dầu màu tương phản lên đỉnh vạch nổi và sống mũi tên để đọc siêu rõ từ xa!).
  - **Cách lắp trong 30 giây (không cần tháo motor hay 2 ốc MT6701 đang bắt)**:
    1. Bắt `2` chân đỡ `14` vào **2 lỗ M3 còn trống** trên tấm xanh (hoặc bắt cả `4` chân vào đủ 4 lỗ `±22, ±16` bằng **`M3×16`** sẵn có; chân dày `3,2 mm` nên vít `M3×16` vẫn ăn hết đai ốc trong khay MT6701 phía dưới).
    2. Đặt thẳng vành thước `13` từ trên xuống khớp vào các chốt định vị của chân đỡ `14` (vành nằm cao `21,5 mm`, cách vỏ chuông quay `3,5 mm`).
    3. Ấn kim chỉ góc `12` (chọn cỡ lỗ vừa tay nhất trong 3 cỡ `a/b/c`) thẳng xuống trục thép `Ø3,17 mm` — mũi kim nằm cao hơn mặt vạch chia **`+4,2 mm`**, quay `360°` tự do không va chạm.


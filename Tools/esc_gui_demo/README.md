# BLDC ESC Demo Studio (`EscDemoStudio`)

Ứng dụng desktop Avalonia UI (.NET 10) thiết kế tối giản, trực quan cho mục đích demo và kiểm chứng toàn bộ tính năng của firmware **`esc_foc_zephyr_f401` (`v3.9.1-foc-f401`)** trên STM32F401CCU6.

## Kiến trúc & Tính năng hỗ trợ (100% Firmware v3.9)

- **Giao diện Swiss Cool Slate Light Theme:** Khung không gian gọn, không `ScrollViewer` ở vỏ chính, vừa khít màn hình `1280x720` và `1360x780`, 4 đồ thị tách biệt cho từng tín hiệu, bảng thông số chỉ đọc không highlight chọn dòng.
- **Thanh an toàn toàn cục (TopBar):** Quét & kết nối cổng USB-C COM (`115200` baud, CRC8) hoặc **`MOCK_SIM`** (mô phỏng vật lý đầy đủ v3.9 khi chưa cắm mạch), chọn tải & điện áp nguồn giả lập, chỉ báo lỗi, `Xóa lỗi`, và **`E-STOP [SPACE]`** dừng khẩn cấp tức thì.
- **Thanh điều khiển bên trái (Control Rail):**
  1. **Hiệu chuẩn 5 bước (`Auto Calib Động Cơ`):** Tự động chạy `CAL_ZERO` -> `FOC_IDENT` (Rs/Ls) -> `FOC_IDENT_FLUX` -> dò MT6701 (`ENC_INFO`) -> `FOC_ALIGN` (nếu có MT6701), kèm nút `Align MT6701`, `Lưu Flash`, `Tải Flash` và chế độ thu gọn.
  2. **4 chế độ vận hành:** Tốc độ (`FOC_RPM`), Vị trí đa vòng (`FOC_POS`), Mô-men (`FOC_IQ`), và Vòng hở SVPWM (`FOC_OPEN`), hỗ trợ chọn nguồn góc (`Encoder MT6701 (I2C1)`, `Hybrid SMO + Ortega`, `SMO`, `Ortega`) và chiều quay `+ CCW` / `- CW` khớp mặt đồng hồ 3D vật lý.
- **5 Tab làm việc (Segmented Pill Tabs):**
  1. **Giám sát 20 Hz:** 4 đồ thị tách biệt (Tốc độ thực/đặt, dòng nguồn `I_Total`, điện áp `V_bus`, dòng mô-men `Iq` thực/đặt).
  2. **Vị trí 360°:** La bàn 360° CCW vẽ bằng Skia khớp đĩa đo in 3D (`0°` Đông, `90°` Bắc, `180°` Tây, `270°` Nam) hỗ trợ click/kéo trực tiếp, chọn nhanh góc cơ bản và đa vòng (`-360°`, `+360°`, `+1080°`), chuỗi `Demo 0-90-180-270-0`, `Đặt Home 0°` bền vững, `Zero tạm`, và 2 đồ thị bám góc & sai số `e_theta`.
  3. **Quỹ đạo & 6-Step:** Chạy quỹ đạo 200 Hz (`TRJ`) dạng Hình thang / Hình sin / Bước nhảy so sánh trực tiếp **FOC (SVPWM)** (`FF=0%` vs `FF=100%`) với **6-Step tiêu chuẩn (`STEP6_TRAJ`, thuần `Pos P -> Speed PI -> duty_cycle` áp hở dòng khớp MATLAB)**; tự học **Anti-Cogging 256 bin** (`FOC_CAL_COGGING`), bật/tắt bù `FOC_COG_EN`, đọc bản đồ 256 bin (`FOC_COG_GET`, pacing 1 gói/lần) kèm phân tích hài không gian (bậc 14, 12, 36) và bảng so sánh A/B tự động.
  4. **Scope & FFT (16 kHz):** Hai chế độ chụp 512 mẫu tốc độ cao có tự động bù mẫu rơi (`FOC_CAP_GET`):
     - **3 pha & FFT:** `Iu`, `Iv`, `Iw` (1x/2x/4x/8x trung bình đồng pha `THETA0`) và phổ Hann FFT `0 - 4 kHz` (`THD`, `f1`, `H5/H7`).
     - **Bước dòng Id (`FOC_ID_SQ`):** Đo đáp ứng bước dòng trục d (`t_r 10-90%`, vọt lố %, tách kênh `Iq`, `Vd`, `Iu`) và giám sát thời gian ISR (`FOC_PERF`).
  5. **Thông số & Tiện ích:** 2 bảng thông số chi tiết chỉ đọc (`20 Hz` & nhận dạng/MT6701/Home/NVM), trình phát nhạc khởi động 3 bè **Chime** (`FOC_CHIME` / `FOC_BOOTSONG`), quản lý **Flash Sector 5 NVM** (`FOC_SAVE` / `FOC_LOAD` / `FOC_NVM_RESET`), benchmark ISR 0V (`FOC_PERF 2`), và tinh chỉnh `Position PID` (`Kp`, `Ki`, `Kd`, `Max RPM`).

## Cách chạy & kiểm thử

Yêu cầu: .NET 10 SDK trên Windows (`win-x64`).

```powershell
# Chạy ứng dụng GUI
dotnet run --project D:\HK261\DTCSUD\BTL_02\Tools\esc_gui_demo\src\EscDemoStudio\EscDemoStudio.csproj

# Chạy toàn bộ unit test và Avalonia Headless UI E2E test
dotnet test D:\HK261\DTCSUD\BTL_02\Tools\esc_gui_demo\EscDemoStudio.sln
```

## Quy trình demo nhanh trên mạch thật (hoặc `MOCK_SIM`)

1. Chọn cổng COM của STM32F401 (hoặc `MOCK_SIM`) và nhấn **Kết nối**. Ứng dụng tự đồng bộ toàn bộ thông số đã lưu trong Flash Sector 5 (`INFO`, `FOC_GET_ID`, `ENC_INFO`, `FOC_HOME_INFO`, `FOC_POS_INFO`, `FOC_COG_INFO`, `FOC_PERF`).
2. Nếu lần đầu chạy động cơ mới: nhấn **Auto Calib Động Cơ (5 bước)**, sau đó nhấn **Lưu Flash** để giữ vĩnh viễn.
3. Chuyển sang tab **Vị trí 360°**: xoay tay về vạch `0°`, nhấn **Đặt Home 0°** -> **Lưu Flash**, rồi nhấn **Demo 0-90-180-270-0** hoặc click trực tiếp lên la bàn.
4. Chuyển sang tab **Quỹ đạo & 6-Step**: chạy lần lượt **FOC FF=0%**, **FOC FF=100%**, và **6-Step**, rồi mở mục **So sánh A/B** hoặc chạy **Học Cogging (8.75s)** để xem bản đồ 256 bin 12N14P.
5. Chuyển sang tab **Scope & FFT**: chụp **3 pha & FFT** khi động cơ đang quay, hoặc dừng về IDLE và chạy **Bước dòng Id** để đo băng thông vòng dòng 16 kHz.
6. Nhấn phím **`SPACE`** bất cứ lúc nào để dừng khẩn cấp (**E-STOP**).

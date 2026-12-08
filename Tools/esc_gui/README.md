# BLDC ESC Studio - Demo 6-Step & FOC GUI (PyQt6 + pyqtgraph)

Giao diện trực quan phục vụ trình diễn hội đồng cho mạch `ESC_BTL_01122026` (STM32F401CCU6), hỗ trợ kết nối USB-C CDC thật hoặc **Mock ESC Simulator** chạy thử offline.

## Tính năng chính
- **Auto Calib 1 chạm**: Tự động hiệu chuẩn điểm 0A (`CAL_ZERO`), nhận dạng `Rs`, `Ls`, từ thông (`FOC_IDENT` / `FOC_IDENT_FLUX`), kiểm tra `MT6701` và nạp bộ tham số tối ưu cho cả 6-Step và FOC.
- **Vận hành nhanh theo thuật toán & chế độ**: Chuyển đổi mượt giữa **6-Step BEMF** (`Tốc độ RPM` / `Duty %`) và **FOC SVPWM** (`Tốc độ RPM` / `Mô-men Iq`, chọn `Hybrid / SMO / Ortega / MT6701`) với các mức đặt nhanh.
- **4 đồ thị thời gian thực tách biệt**: `Tốc độ (RPM)`, `Dòng nguồn I_Total (A)`, `Điện áp Bus V_bus (V)`, và `Dòng mô-men Iq (A)` / `Duty (%)`, kèm tab **Sóng 3 pha & Phổ FFT (16 kHz)** tách riêng từng pha `Iu`, `Iv`, `Iw`.

## Chạy GUI & Chạy Test

```powershell
# Chạy GUI (có sẵn MOCK_SIM A2212 1000KV và tự quét cổng USB-C COM thật)
python run_gui.py

# Chạy kiểm thử Protocol, Simulator, Auto Calib và PyQt6 Demo GUI
$env:QT_QPA_PLATFORM = "offscreen"
$env:PYTHONPATH = "$PWD"
pytest -v tests/test_auto_calib.py tests/test_gui_integration.py tests/test_protocol.py tests/test_simulator.py
```

## Phím tắt an toàn
- **`Spacebar`**: Kích hoạt **E-STOP** (gửi `STOP` cắt ngay 6 FET về `IDLE`).
- Ngắt kết nối hoặc đóng cửa sổ: Tự động gửi lệnh `STOP` trước khi đóng cổng COM.

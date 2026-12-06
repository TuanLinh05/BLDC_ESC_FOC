# ESC_BTL_01122026 Sensorless 6-Step & Bring-Up GUI (PyQt6 + pyqtgraph)

Ứng dụng kiểm thử & điều khiển từng giai đoạn (GĐ 1: Cảm biến không tải → GĐ 2: FET tĩnh & ZCD & Cặp chéo → GĐ 3: TIM1 PWM Dead-Time → GĐ 4: 6-Step Open-Loop → **GĐ 5: Sensorless 6-Step BEMF vòng kín A2212 1000KV**), tích hợp sẵn **Mock ESC Simulator** mô phỏng đúng mạch `ESC_BTL_01122026` + động cơ ảo A2212 để chạy thử không cần mạch thật.

## Chạy GUI & Chạy Test

```powershell
# Chạy GUI (mặc định có sẵn tùy chọn MOCK_SIM và tự quét cổng USB-C COM thật)
python run_gui.py

# Chạy toàn bộ bộ test (Protocol, Simulator vật lý, PyQt6 GUI Offscreen & Cross-Language C99 <-> Python)
$env:QT_QPA_PLATFORM = "offscreen"
$env:PYTHONPATH = "$PWD"
pytest -v tests
```

## Phím tắt an toàn
- **`Spacebar`**: Kích hoạt **E-STOP** (cắt ngay 6 FET về `ALL_OFF`).
- Ngắt kết nối hoặc đóng cửa sổ: Tự động gửi lệnh `STOP` trước khi đóng cổng COM.

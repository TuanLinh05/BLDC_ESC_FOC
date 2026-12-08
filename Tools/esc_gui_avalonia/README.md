# BLDC ESC Studio (Avalonia UI .NET 10)

Giao diện demo đồ án `ESC_BTL_01122026` (STM32F401 BLDC 6-Step Sensorless & FOC SVPWM) được xây dựng trên Avalonia UI 12.1.6 (.NET 10), áp dụng MVVM (`CommunityToolkit.Mvvm`), reactive pipeline (`R3`), vẽ đồ thị Skia thuần (`SeparatedPlotControl`), và bảng `TableView`.

## Chạy ứng dụng

```powershell
Set-Location D:\HK261\DTCSUD\BTL_02\Tools\esc_gui_avalonia
dotnet run --project src/EscStudio
```

Mặc định cổng `MOCK_SIM (ESC_BTL_01122026)` có sẵn để demo không cần phần cứng, hoặc chọn cổng `COMx` khi cắm mạch STM32F401 qua USB-C.

## Chạy kiểm thử (Headless xUnit)

```powershell
Set-Location D:\HK261\DTCSUD\BTL_02\Tools\esc_gui_avalonia
dotnet test EscStudio.sln --logger "console;verbosity=normal"
```

## Cấu trúc thư mục

- `src/EscStudio/Core/`: Giao thức UART + CRC8 (`EscProtocol`), preset A2212 1000KV (`OptimizedPresets`), simulator (`EscBoardSimulator`), serial/mock transport (`EscTransport`), máy trạng thái Auto Calib (`AutoCalibCoordinator`), phân tích FFT Hann (`ScopeFftAnalyzer`).
- `src/EscStudio/Controls/`: `SeparatedPlotControl` (vẽ đồ thị Skia tách biệt từng đại lượng) và `StatusHelper`.
- `src/EscStudio/ViewModels/`: `MainViewModel`, `TelemetryRowItem`.
- `src/EscStudio/Resources/` & `Styles/`: Design tokens Light/Dark, typography, spacing, global styles.
- `src/EscStudio/Views/`: `MainWindow`, `TopBarView`, `ControlRailView`, `KpiRowView`.
- `tests/EscStudio.Tests/`: Unit tests giao thức, AutoCalib với `FakeTimeProvider`, và Avalonia Headless UI tests.

using System.Globalization;
using Avalonia.Media;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using R3;

namespace EscDemoStudio.ViewModels;

public sealed partial class PositionViewModel : ObservableObject, IDisposable
{
    private const int PlotWindow = 250;

    private static readonly Color PosActualColor = Color.Parse("#0047B3");
    private static readonly Color PosTargetColor = Color.Parse("#D97706");
    private static readonly Color PosErrorColor = Color.Parse("#DC2626");

    private readonly IEscTransport _transport;
    private readonly TimeProvider _timeProvider;
    private readonly Action<Action> _runOnUi;
    private readonly Action<string, StatusTone> _setFeedback;
    private readonly Func<bool> _isEncoderCalibrated;

    private readonly Queue<double> _tBuf = new(PlotWindow + 4);
    private readonly Queue<double> _posBuf = new(PlotWindow + 4);
    private readonly Queue<double> _tgtBuf = new(PlotWindow + 4);
    private readonly Queue<double> _errBuf = new(PlotWindow + 4);
    private double _lastSampleT = double.NegativeInfinity;

    private IDisposable? _demoSub;
    private int _demoStepIdx;
    private bool _pidSyncedOnce;

    public PositionViewModel(
        IEscTransport transport,
        TimeProvider timeProvider,
        Action<Action> runOnUi,
        Action<string, StatusTone> setFeedback,
        Func<bool> isEncoderCalibrated)
    {
        _transport = transport;
        _timeProvider = timeProvider;
        _runOnUi = runOnUi;
        _setFeedback = setFeedback;
        _isEncoderCalibrated = isEncoderCalibrated;

        _posPlot = new PlotSeriesData([], [], null, 90.0, false, PosActualColor, PosTargetColor, "Góc thực", "Góc đặt", "Thời gian (s)", "Độ (deg)");
        _posErrorPlot = new PlotSeriesData([], [], null, 2.0, false, PosErrorColor, null, "Sai số e_theta", null, "Thời gian (s)", "Độ (deg)");
    }

    [ObservableProperty] private double _actualDeg;
    [ObservableProperty] private double _targetDeg;
    [ObservableProperty] private double _errorDeg;
    [ObservableProperty] private string _actualDegText = "0.00 deg";
    [ObservableProperty] private string _targetDegText = "0.0 deg";
    [ObservableProperty] private string _errorDegText = "0.00 deg";
    [ObservableProperty] private string _homeStatusText = "Home 0 deg: Chưa lưu";
    [ObservableProperty] private StatusTone _homeStatusTone = StatusTone.Neutral;

    [ObservableProperty] private decimal? _targetInputDeg = 90m;
    [ObservableProperty] private bool _isDialDemoRunning;
    [ObservableProperty] private string _dialDemoButtonText = "Demo 0-90-180-270-0";

    [ObservableProperty] private PlotSeriesData _posPlot;
    [ObservableProperty] private PlotSeriesData _posErrorPlot;
    [ObservableProperty] private string _posPlotBadge = "0.00 deg";
    [ObservableProperty] private string _posErrorBadge = "0.00 deg";

    // Position PID tuning parameters (synced from POS_INFO; defaults match v3.9 COM23 bench)
    [ObservableProperty] private decimal? _posKpDeg = 6.0m;
    [ObservableProperty] private decimal? _posKiDegs = 45.0m;
    [ObservableProperty] private decimal? _posKdRatio = 0.15m;
    [ObservableProperty] private decimal? _posMaxRpm = 1500m;

    partial void OnIsDialDemoRunningChanged(bool value)
    {
        DialDemoButtonText = value ? "Dừng Demo Dial" : "Demo 0-90-180-270-0";
    }

    [RelayCommand]
    public void GoToAngle(object? parameter)
    {
        double deg;
        if (parameter is double d)
        {
            deg = d;
        }
        else if (parameter is int i)
        {
            deg = i;
        }
        else if (parameter is string s && double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsed))
        {
            deg = parsed;
        }
        else
        {
            deg = (double)(TargetInputDeg ?? 0m);
        }

        CommandAngleDeg(deg);
    }

    public void CommandAngleDeg(double deg)
    {
        if (!_transport.IsConnected)
        {
            _setFeedback("Chưa kết nối ESC", StatusTone.Warning);
            return;
        }
        if (!_isEncoderCalibrated())
        {
            _setFeedback("Chưa căn chỉnh MT6701 - hãy nhấn Align MT6701 hoặc Auto Calib trước", StatusTone.Warning);
            return;
        }

        double clamped = Math.Clamp(deg, -360000.0, 360000.0);
        bool trimmedSpeedTurns = false;
        if (Math.Abs(clamped) <= 360.0 && Math.Abs(ActualDeg - clamped) > 1440.0)
        {
            // Avoid violent multi-dozen-turn unwind when entering Position mode right after high-RPM Speed spin
            double baseTurnsDeg = Math.Round((ActualDeg - clamped) / 360.0) * 360.0;
            clamped += baseTurnsDeg;
            trimmedSpeedTurns = true;
        }
        int mdeg = (int)Math.Round(clamped * 1000.0);
        TargetDeg = clamped;
        TargetInputDeg = (decimal)Math.Round(clamped, 1);
        TargetDegText = string.Create(CultureInfo.InvariantCulture, $"{clamped:0.0} deg");
        _transport.SendCommand(EscProtocol.BuildFocPos(mdeg));
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _setFeedback(
            trimmedSpeedTurns
                ? string.Create(CultureInfo.InvariantCulture, $"Tới {deg:0.0} deg (rút gọn số vòng dư sau chế độ tốc độ - nhấn Zero tạm nếu cần)")
                : string.Create(CultureInfo.InvariantCulture, $"Điều khiển vị trí tới {clamped:0.0} deg (CCW)"),
            StatusTone.Info);
    }

    [RelayCommand]
    public void ToggleDialDemo()
    {
        if (IsDialDemoRunning)
        {
            StopDialDemo();
            _setFeedback("Đã dừng chuỗi Demo 360 deg", StatusTone.Neutral);
            return;
        }
        if (!_transport.IsConnected)
        {
            _setFeedback("Chưa kết nối ESC", StatusTone.Warning);
            return;
        }
        if (!_isEncoderCalibrated())
        {
            _setFeedback("Chưa căn chỉnh MT6701 - hãy chạy Auto Calib hoặc Align MT6701 trước", StatusTone.Warning);
            return;
        }

        IsDialDemoRunning = true;
        _demoStepIdx = 0;
        CommandAngleDeg(OptimizedPresets.DialDemoSequenceDeg[_demoStepIdx]);
        _demoStepIdx = 1;

        _demoSub?.Dispose();
        _demoSub = Observable.Interval(TimeSpan.FromMilliseconds(1200), _timeProvider)
            .Subscribe(_ => _runOnUi(() =>
            {
                if (!IsDialDemoRunning)
                {
                    return;
                }
                if (_demoStepIdx >= OptimizedPresets.DialDemoSequenceDeg.Length)
                {
                    StopDialDemo();
                    _setFeedback("Hoàn tất chuỗi Demo Dial 0 -> 90 -> 180 -> 270 -> 0 deg", StatusTone.Success);
                    return;
                }
                CommandAngleDeg(OptimizedPresets.DialDemoSequenceDeg[_demoStepIdx]);
                _demoStepIdx++;
            }));
    }

    public void StopDialDemo()
    {
        _demoSub?.Dispose();
        _demoSub = null;
        IsDialDemoRunning = false;
    }

    [RelayCommand]
    public void SetHomeZero()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        StopDialDemo();
        ClearPlots();
        _transport.SendCommand(EscProtocol.BuildFocHomeSet());
        _transport.SendCommand(EscProtocol.BuildFocHomeInfo());
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _setFeedback("Đã đặt góc hiện tại làm gốc 0 deg (Home) - nhấn Lưu Flash để giữ sau khi tắt nguồn", StatusTone.Success);
    }

    [RelayCommand]
    public void ZeroPosition()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        StopDialDemo();
        ClearPlots();
        _transport.SendCommand(EscProtocol.BuildFocPosZero());
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _setFeedback("Đã đặt lại tọa độ vị trí về 0 deg (tạm thời)", StatusTone.Info);
    }

    [RelayCommand]
    public void ApplyPosPid()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        int kp = Math.Clamp((int)Math.Round((double)(PosKpDeg ?? 6.0m) * 1000.0), 0, 50000);
        int ki = Math.Clamp((int)Math.Round((double)(PosKiDegs ?? 45.0m) * 1000.0), 0, 50000);
        int kd = Math.Clamp((int)Math.Round((double)(PosKdRatio ?? 0.15m) * 1000.0), 0, 1000);
        int maxRpm = Math.Clamp((int)Math.Round((double)(PosMaxRpm ?? 1500m)), 100, 6000);
        _transport.SendCommand(EscProtocol.BuildFocPosCfg(kp, ki, kd, maxRpm));
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _setFeedback(string.Create(CultureInfo.InvariantCulture, $"Đã nạp Position PID: Kp={kp / 1000.0:0.0}, Ki={ki / 1000.0:0.0}, Kd={kd / 1000.0:0.00}, Max={maxRpm} RPM"), StatusTone.Info);
    }

    [RelayCommand]
    public void ResetPosPidDefaults()
    {
        PosKpDeg = OptimizedPresets.PosKpMrpmDeg / 1000.0m;
        PosKiDegs = OptimizedPresets.PosKiMrpmDegs / 1000.0m;
        PosKdRatio = OptimizedPresets.PosKdMilli / 1000.0m;
        PosMaxRpm = OptimizedPresets.PosMaxRpm;
        ApplyPosPid();
    }

    public void OnPosInfo(PosInfoSnapshot pos, int tMs, bool paused)
    {
        ActualDeg = pos.PosDeg;
        TargetDeg = pos.TargetDeg;
        ErrorDeg = pos.ErrorDeg;
        ActualDegText = string.Create(CultureInfo.InvariantCulture, $"{pos.PosDeg:0.00} deg");
        TargetDegText = string.Create(CultureInfo.InvariantCulture, $"{pos.TargetDeg:0.0} deg");
        ErrorDegText = string.Create(CultureInfo.InvariantCulture, $"{pos.ErrorDeg:+0.00;-0.00;0.00} deg");
        PosPlotBadge = ActualDegText;
        PosErrorBadge = ErrorDegText;

        if (!_pidSyncedOnce)
        {
            _pidSyncedOnce = true;
            PosKpDeg = pos.KpMrpmDeg / 1000.0m;
            PosKiDegs = pos.KiMrpmDegs / 1000.0m;
            PosKdRatio = pos.KdMilli / 1000.0m;
            PosMaxRpm = pos.MaxRpm;
        }

        if (!paused)
        {
            PushPlotSample(tMs / 1000.0, pos.PosDeg, pos.TargetDeg, pos.ErrorDeg);
        }
    }

    public void OnTrajectorySample(TrajectoryFrame trj, bool paused)
    {
        ActualDeg = trj.PosDeg;
        TargetDeg = trj.PosRefDeg;
        ErrorDeg = trj.PosErrorDeg;
        ActualDegText = string.Create(CultureInfo.InvariantCulture, $"{trj.PosDeg:0.00} deg");
        TargetDegText = string.Create(CultureInfo.InvariantCulture, $"{trj.PosRefDeg:0.0} deg");
        ErrorDegText = string.Create(CultureInfo.InvariantCulture, $"{trj.PosErrorDeg:+0.00;-0.00;0.00} deg");
        PosPlotBadge = ActualDegText;
        PosErrorBadge = ErrorDegText;

        if (!paused && (_tBuf.Count == 0 || (trj.TMs * 0.001 - _lastSampleT) >= 0.045))
        {
            PushPlotSample(trj.TMs * 0.001, trj.PosDeg, trj.PosRefDeg, trj.PosErrorDeg);
        }
    }

    public void MarkPidSyncNeeded()
    {
        _pidSyncedOnce = false;
    }

    public void OnHomeInfo(HomeInfoSnapshot home)
    {
        if (home.HomeCalibrated)
        {
            HomeStatusText = string.Create(CultureInfo.InvariantCulture, $"Home 0 deg: Đã đặt ({home.HomeDeg:0.0} deg)");
            HomeStatusTone = StatusTone.Success;
        }
        else
        {
            HomeStatusText = "Home 0 deg: Chưa lưu";
            HomeStatusTone = StatusTone.Neutral;
        }
    }

    public void ClearPlots()
    {
        _tBuf.Clear();
        _posBuf.Clear();
        _tgtBuf.Clear();
        _errBuf.Clear();
        _lastSampleT = double.NegativeInfinity;
        PublishPlots();
    }

    public void ResetOnDisconnect()
    {
        StopDialDemo();
        _pidSyncedOnce = false;
        ActualDeg = 0.0;
        TargetDeg = 0.0;
        ErrorDeg = 0.0;
        ActualDegText = "0.00 deg";
        TargetDegText = "0.0 deg";
        ErrorDegText = "0.00 deg";
        HomeStatusText = "Home 0 deg: Chưa lưu";
        HomeStatusTone = StatusTone.Neutral;
    }

    private void PushPlotSample(double tS, double posDeg, double tgtDeg, double errDeg)
    {
        if (_tBuf.Count > 0 && tS < _lastSampleT)
        {
            _tBuf.Clear();
            _posBuf.Clear();
            _tgtBuf.Clear();
            _errBuf.Clear();
        }
        _lastSampleT = tS;
        Enqueue(_tBuf, tS);
        Enqueue(_posBuf, posDeg);
        Enqueue(_tgtBuf, tgtDeg);
        Enqueue(_errBuf, errDeg);
        PublishPlots();
    }

    private void PublishPlots()
    {
        double[] tArr = [.. _tBuf];
        PosPlot = new PlotSeriesData(tArr, [.. _posBuf], [.. _tgtBuf], 30.0, false, PosActualColor, PosTargetColor, "Góc thực", "Góc đặt", "Thời gian (s)", "Độ (deg)");
        PosErrorPlot = new PlotSeriesData(tArr, [.. _errBuf], null, 1.0, false, PosErrorColor, null, "Sai số e_theta", null, "Thời gian (s)", "Độ (deg)");
    }

    private static void Enqueue(Queue<double> q, double val)
    {
        if (q.Count >= PlotWindow)
        {
            q.Dequeue();
        }
        q.Enqueue(val);
    }

    public void Dispose()
    {
        StopDialDemo();
    }
}

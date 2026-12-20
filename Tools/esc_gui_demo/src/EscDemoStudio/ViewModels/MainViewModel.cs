using System.Collections.ObjectModel;
using System.Globalization;
using Avalonia.Media;
using Avalonia.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using R3;

namespace EscDemoStudio.ViewModels;

public sealed partial class MainViewModel : ObservableObject, IDisposable
{
    private const int PlotWindow = 250;

    private static readonly Color SpeedColor = Color.Parse("#0052CC");
    private static readonly Color TargetColor = Color.Parse("#64748B");
    private static readonly Color ItotColor = Color.Parse("#DC2626");
    private static readonly Color VbusColor = Color.Parse("#6D28D9");
    private static readonly Color IqColor = Color.Parse("#15803D");
    private static readonly Color IqRefColor = Color.Parse("#D97706");

    private readonly IEscTransport _transport;
    private readonly AutoCalibCoordinator _autoCalib;
    private readonly TimeProvider _timeProvider;
    private readonly IDisposable _subscriptions;
    private IDisposable? _posPollSub;

    // 20 Hz Telemetry ring buffers (Tab 1)
    private readonly Queue<double> _tBuf = new(PlotWindow + 4);
    private readonly Queue<double> _rpmBuf = new(PlotWindow + 4);
    private readonly Queue<double> _targetRpmBuf = new(PlotWindow + 4);
    private readonly Queue<double> _itotBuf = new(PlotWindow + 4);
    private readonly Queue<double> _vbusBuf = new(PlotWindow + 4);
    private readonly Queue<double> _iqBuf = new(PlotWindow + 4);
    private readonly Queue<double> _iqRefBuf = new(PlotWindow + 4);
    private double _lastLiveSampleT = double.NegativeInfinity;

    private TelemetryFrame? _lastTelemetry;
    private FocFrame? _lastFoc;
    private int? _targetRpmFoc;
    private bool _syncingSetpoint;
    private bool _encPresent;
    private bool _encCalibrated;
    private double _encZeroDeg;
    private int _encDir = 1;
    private bool _homeCalibrated;
    private double _homeDeg;
    private bool _standaloneAlignActive;
    private bool _sawStandaloneAlignEnc;
    private bool _calibCompletedUnsaved;
    private string _fwVersion = "v3.9.1-foc-f401";

    public MainViewModel(
        IEscTransport transport,
        AutoCalibCoordinator? autoCalib = null,
        TimeProvider? timeProvider = null)
    {
        _transport = transport;
        _timeProvider = timeProvider ?? TimeProvider.System;
        _autoCalib = autoCalib ?? new AutoCalibCoordinator(transport, _timeProvider);

        Position = new PositionViewModel(_transport, _timeProvider, RunOnUi, SetFeedback, () => _encCalibrated);
        Trajectory = new TrajectoryViewModel(_transport, _timeProvider, RunOnUi, SetFeedback, () => _encCalibrated);
        Scope = new ScopeViewModel(_transport, _timeProvider, RunOnUi, SetFeedback);
        Utilities = new UtilitiesViewModel(_transport, SetFeedback, QueryAllStatus, () => IsConnected && IsMotorIdle);

        Ports = [];
        LoadPresets = new ObservableCollection<LoadPresetChoice>(EscBoardSimulator.AllLoadChoices);
        _selectedLoadPreset = LoadPresets.First(c => c.Preset == LoadPreset.A2212Motor);
        ObserverChoices = new ObservableCollection<OptimizedPresets.ObserverChoice>(OptimizedPresets.FocObserverChoices);
        _selectedObserver = ObserverChoices[0];

        PresetChips =
        [
            new("60", 60, v => SetSetpoint(v)),
            new("300", 300, v => SetSetpoint(v)),
            new("1000", 1000, v => SetSetpoint(v)),
            new("3000", 3000, v => SetSetpoint(v)),
        ];

        _speedPlot = MakeEmptyPlot(SpeedColor, TargetColor, "RPM thực", "RPM đặt", "Thời gian (s)", "RPM", 500.0, true);
        _itotPlot = MakeEmptyPlot(ItotColor, null, "I_Total", null, "Thời gian (s)", "Ampe (A)", 0.6, true);
        _vbusPlot = MakeEmptyPlot(VbusColor, null, "V_bus", null, "Thời gian (s)", "Volt (V)", 0.6, false);
        _effortPlot = MakeEmptyPlot(IqColor, IqRefColor, "Iq thực", "Iq đặt", "Thời gian (s)", "Ampe (A)", 0.8, false);

        var bag = Disposable.CreateBuilder();
        _transport.ConnectedChanged.Subscribe(e => RunOnUi(() => OnConnectedChanged(e))).AddTo(ref bag);
        _transport.TelemetryReceived.Subscribe(f => RunOnUi(() => OnTelemetry(f))).AddTo(ref bag);
        _transport.FocReceived.Subscribe(f => RunOnUi(() => OnFoc(f))).AddTo(ref bag);
        _transport.TrajectoryReceived.Subscribe(f => RunOnUi(() => OnTrajectory(f))).AddTo(ref bag);
        _transport.ScopeSampleReceived.Subscribe(s => RunOnUi(() => Scope.OnScopeSample(s))).AddTo(ref bag);
        _transport.ResponseReceived.Subscribe(r => RunOnUi(() => OnResponse(r))).AddTo(ref bag);

        _autoCalib.StageChanged.Subscribe(e => RunOnUi(() => OnCalibStage(e))).AddTo(ref bag);
        _autoCalib.Completed.Subscribe(r => RunOnUi(() => OnCalibCompleted(r))).AddTo(ref bag);
        _autoCalib.Failed.Subscribe(msg => RunOnUi(() => OnCalibFailed(msg))).AddTo(ref bag);
        _autoCalib.Cancelled.Subscribe(_ => RunOnUi(OnCalibCancelled)).AddTo(ref bag);
        _subscriptions = bag.Build();

        SyncDriveModeUi();
        RefreshPorts();
    }

    public IEscTransport Transport => _transport;
    public AutoCalibCoordinator AutoCalib => _autoCalib;
    public PositionViewModel Position { get; }
    public TrajectoryViewModel Trajectory { get; }
    public ScopeViewModel Scope { get; }
    public UtilitiesViewModel Utilities { get; }

    public TelemetryFrame? LastTelemetry => _lastTelemetry;
    public FocFrame? LastFoc => _lastFoc;
    public bool IsEncoderCalibrated => _encCalibrated;
    public bool IsMotorIdle => _lastTelemetry is null || _lastTelemetry.Value.Mode == EscMode.Idle;

    public ObservableCollection<PortEntry> Ports { get; }
    public ObservableCollection<LoadPresetChoice> LoadPresets { get; }
    public ObservableCollection<OptimizedPresets.ObserverChoice> ObserverChoices { get; }
    public ObservableCollection<PresetChipItem> PresetChips { get; }

    // TopBar State
    [ObservableProperty] private PortEntry? _selectedPort;
    [ObservableProperty] private LoadPresetChoice _selectedLoadPreset;
    [ObservableProperty] private decimal? _mockVbusVolts = 12.1m;
    [ObservableProperty] private bool _isConnected;
    [ObservableProperty] private bool _isMockConnected;
    [ObservableProperty] private bool _canClearFault;
    [ObservableProperty] private string _connectButtonText = "Kết nối";
    [ObservableProperty] private string _safetyStatusText = "Chờ kết nối";
    [ObservableProperty] private StatusTone _safetyStatusTone = StatusTone.Neutral;

    // Auto-Calib & Setup Card State
    [ObservableProperty] private bool _isCalibRunning;
    [ObservableProperty] private bool _isCalibExpanded = true;
    [ObservableProperty] private string _calibToggleText = "Thu gọn";
    [ObservableProperty] private string _calibStatusText = "Chưa Calib";
    [ObservableProperty] private StatusTone _calibStatusTone = StatusTone.Neutral;
    [ObservableProperty] private double _calibStepProgress;
    [ObservableProperty] private string _calibStageText = "Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux, MT6701).";
    [ObservableProperty] private string _rsText = "Rs: 105 mOhm";
    [ObservableProperty] private string _lsText = "Ls: 25 uH";
    [ObservableProperty] private string _fluxText = "Flux: 895 uWb";
    [ObservableProperty] private string _encoderText = "MT6701: --";
    [ObservableProperty] private string _calibCompactSummary = "Rs: 105 mOhm | Ls: 25 uH | MT6701: --";

    // Left Rail 4-Way Drive Control State
    [ObservableProperty] private DriveControlMode _driveMode = DriveControlMode.Speed;
    [ObservableProperty] private bool _isSpeedModeSelected = true;
    [ObservableProperty] private bool _isPositionModeSelected;
    [ObservableProperty] private bool _isTorqueModeSelected;
    [ObservableProperty] private bool _isOpenLoopModeSelected;
    [ObservableProperty] private bool _showObserverSelector = true;
    [ObservableProperty] private bool _showDirectionSelector = true;
    [ObservableProperty] private bool _showPositionQuickRow;
    [ObservableProperty] private bool _showOpenLoopVqRow;

    [ObservableProperty] private bool _isDirectionPos = true;
    [ObservableProperty] private bool _isDirectionNeg;
    [ObservableProperty] private OptimizedPresets.ObserverChoice _selectedObserver;
    [ObservableProperty] private decimal? _openLoopVqMv = OptimizedPresets.FocDefaultOpenVqMv;
    [ObservableProperty] private string _setpointTitle = "Tốc độ đặt (RPM)";
    [ObservableProperty] private decimal _setpointMinimum = 1m;
    [ObservableProperty] private decimal _setpointMaximum = 10000m;
    [ObservableProperty] private decimal _setpointIncrement = 50m;
    [ObservableProperty] private decimal? _setpointValue = 1000m;
    [ObservableProperty] private double _setpointSliderMin = 1.0;
    [ObservableProperty] private double _setpointSliderMax = 10000.0;
    [ObservableProperty] private double _setpointSliderValue = 1000.0;
    [ObservableProperty] private string _profileNote = "FOC v3.9.1: 16 kHz SVPWM, Anti-Cogging 256 bin; 6-Step thuần Pos P -> Speed PI -> Duty.";

    // KPI Row State
    [ObservableProperty] private string _kpiPrimaryLabel = "TỐC ĐỘ ĐỘNG CƠ";
    [ObservableProperty] private string _kpiPrimaryValue = "0 RPM";
    [ObservableProperty] private string _kpiPrimarySub = "Đặt: -- | Góc: 0.0 deg";
    [ObservableProperty] private string _kpiBusValue = "--.- V";
    [ObservableProperty] private string _kpiBusSub = "P: 0.0 W | VDDA: -- V";
    [ObservableProperty] private string _kpiCurrentValue = "0.00 A";
    [ObservableProperty] private string _kpiCurrentSub = "Iq: +0.00 A | Id: +0.00 A";
    [ObservableProperty] private string _kpiStateText = "IDLE (CHỜ LỆNH)";
    [ObservableProperty] private StatusTone _kpiStateTone = StatusTone.Neutral;
    [ObservableProperty] private string _kpiStateSub = "Chờ kết nối STM32F401";

    // Workspace Tabs & Tab 1 Live 20 Hz Plots
    [ObservableProperty] private int _selectedTabIndex;
    [ObservableProperty] private bool _isPlotsPaused;
    [ObservableProperty] private string _pauseButtonText = "Tạm dừng";

    [ObservableProperty] private PlotSeriesData _speedPlot;
    [ObservableProperty] private PlotSeriesData _itotPlot;
    [ObservableProperty] private PlotSeriesData _vbusPlot;
    [ObservableProperty] private PlotSeriesData _effortPlot;
    [ObservableProperty] private string _speedBadge = "--";
    [ObservableProperty] private string _itotBadge = "--";
    [ObservableProperty] private string _vbusBadge = "--";
    [ObservableProperty] private string _effortBadge = "--";

    // Footer Feedback
    [ObservableProperty] private string _feedbackText = "Sẵn sàng - Chọn cổng COM hoặc MOCK_SIM rồi nhấn Kết nối";
    [ObservableProperty] private StatusTone _feedbackTone = StatusTone.Neutral;

    public bool CanRunCalibOrDrive => IsConnected && !IsCalibRunning;
    public bool IsDisconnected => !IsConnected;
    public bool IsCalibCollapsed => !IsCalibExpanded;

    partial void OnIsConnectedChanged(bool value)
    {
        OnPropertyChanged(nameof(CanRunCalibOrDrive));
        OnPropertyChanged(nameof(IsDisconnected));
    }

    partial void OnIsCalibRunningChanged(bool value) => OnPropertyChanged(nameof(CanRunCalibOrDrive));

    partial void OnIsCalibExpandedChanged(bool value)
    {
        CalibToggleText = value ? "Thu gọn" : "Mở rộng";
        OnPropertyChanged(nameof(IsCalibCollapsed));
    }

    partial void OnSelectedLoadPresetChanged(LoadPresetChoice value)
    {
        if (value is not null)
        {
            _transport.SetMockLoad(value.Preset);
        }
    }

    partial void OnMockVbusVoltsChanged(decimal? value)
    {
        if (value is decimal v)
        {
            _transport.SetMockVbus((double)v);
        }
    }

    partial void OnSelectedObserverChanged(OptimizedPresets.ObserverChoice value)
    {
        if (DriveMode == DriveControlMode.Speed)
        {
            SyncDriveModeUi();
        }
    }

    partial void OnSetpointValueChanged(decimal? value)
    {
        if (_syncingSetpoint || value is not decimal v)
        {
            return;
        }
        _syncingSetpoint = true;
        SetpointSliderValue = Math.Clamp((double)v, SetpointSliderMin, SetpointSliderMax);
        _syncingSetpoint = false;
    }

    partial void OnSetpointSliderValueChanged(double value)
    {
        if (_syncingSetpoint)
        {
            return;
        }
        _syncingSetpoint = true;
        SetpointValue = Math.Clamp((decimal)Math.Round(value), SetpointMinimum, SetpointMaximum);
        _syncingSetpoint = false;
    }

    partial void OnIsPlotsPausedChanged(bool value)
    {
        PauseButtonText = value ? "Tiếp tục" : "Tạm dừng";
    }

    [RelayCommand]
    public void RefreshPorts()
    {
        string? prev = SelectedPort?.PortId;
        Ports.Clear();
        foreach (PortEntry item in _transport.EnumeratePorts())
        {
            Ports.Add(item);
        }
        SelectedPort = Ports.FirstOrDefault(p => p.PortId == prev) ?? Ports.FirstOrDefault();
    }

    [RelayCommand]
    public void ToggleConnect()
    {
        if (_transport.IsConnected)
        {
            Disconnect();
        }
        else
        {
            ConnectSelected();
        }
    }

    public void ConnectSelected()
    {
        if (SelectedPort is null)
        {
            return;
        }
        _transport.Connect(SelectedPort.PortId, SelectedLoadPreset.Preset);
        QueryAllStatus();
    }

    public void QueryAllStatus()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        // 7 lock-free read queries (< STM32 g_cmd_q depth 20) to sync Flash-loaded state immediately!
        _transport.SendCommand(EscProtocol.BuildInfo());
        _transport.SendCommand(EscProtocol.BuildFocGetId());
        _transport.SendCommand(EscProtocol.BuildEncInfo());
        _transport.SendCommand(EscProtocol.BuildFocHomeInfo());
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _transport.SendCommand(EscProtocol.BuildFocCogInfo());
        _transport.SendCommand(EscProtocol.BuildFocPerf());
    }

    public void Disconnect()
    {
        StopPosPolling();
        Scope.StopPollingAndRepair();
        Position.StopDialDemo();
        Trajectory.StopBackgroundWork();
        if (_autoCalib.IsRunning)
        {
            _autoCalib.Cancel();
        }
        _transport.Disconnect();
    }

    [RelayCommand]
    public void TriggerEstop()
    {
        Scope.StopPollingAndRepair();
        Position.StopDialDemo();
        Trajectory.StopBackgroundWork();
        _standaloneAlignActive = false;
        _sawStandaloneAlignEnc = false;
        if (_autoCalib.IsRunning)
        {
            _autoCalib.Cancel();
        }
        _transport.SendCommand(EscProtocol.BuildStop());
        SetFeedback("Đã gửi lệnh dừng khẩn cấp an toàn (STOP / E-STOP)", StatusTone.Warning);
    }

    [RelayCommand]
    public void ClearFault()
    {
        _transport.SendCommand(EscProtocol.BuildClear());
    }

    [RelayCommand]
    public void ToggleCalibExpanded()
    {
        IsCalibExpanded = !IsCalibExpanded;
    }

    [RelayCommand]
    public void StartAutoCalib()
    {
        Position.StopDialDemo();
        Trajectory.StopBackgroundWork();
        if (_autoCalib.Start())
        {
            IsCalibRunning = true;
        }
    }

    [RelayCommand]
    public void AlignEncoder()
    {
        if (!CanRunCalibOrDrive)
        {
            return;
        }
        if (!IsMotorIdle)
        {
            _transport.SendCommand(EscProtocol.BuildStop());
        }
        _standaloneAlignActive = true;
        _sawStandaloneAlignEnc = false;
        _transport.SendCommand(EscProtocol.BuildFocAlign());
        SetFeedback("Đang căn chỉnh góc điện 0 deg & chiều quay MT6701 (FOC_ALIGN)...", StatusTone.Info);
    }

    [RelayCommand]
    public void SelectDriveMode(string modeKey)
    {
        DriveMode = modeKey switch
        {
            "position" => DriveControlMode.Position,
            "torque" => DriveControlMode.Torque,
            "open" => DriveControlMode.OpenLoop,
            _ => DriveControlMode.Speed,
        };
        SyncDriveModeUi();

        // Conveniently switch right workspace tab to Position Dial when user selects Position mode
        if (DriveMode == DriveControlMode.Position && SelectedTabIndex == 0)
        {
            SelectedTabIndex = 1;
        }
    }

    [RelayCommand]
    public void SelectDirection(string dir)
    {
        bool neg = string.Equals(dir, "neg", StringComparison.Ordinal);
        IsDirectionPos = !neg;
        IsDirectionNeg = neg;
    }

    public void SetSetpoint(int value)
    {
        SetpointValue = Math.Clamp(value, SetpointMinimum, SetpointMaximum);
    }

    [RelayCommand]
    public void StartMotor()
    {
        if (!CanRunCalibOrDrive)
        {
            return;
        }
        Position.StopDialDemo();
        int val = (int)Math.Round(SetpointValue ?? SetpointMinimum);
        int dir = IsDirectionNeg ? 1 : 0;
        FocSensorMode sensor = SelectedObserver.Mode;

        switch (DriveMode)
        {
            case DriveControlMode.Speed:
                _targetRpmFoc = dir == 1 ? -val : val;
                _transport.SendCommand(EscProtocol.BuildFocRpm(val, dir, sensor));
                SetFeedback($"Chạy FOC Tốc độ @ {val} RPM ({(dir == 0 ? "+ CCW" : "- CW")}, {SelectedObserver.Label})", StatusTone.Info);
                break;

            case DriveControlMode.Position:
                _targetRpmFoc = null;
                Position.CommandAngleDeg(val);
                break;

            case DriveControlMode.Torque:
                _targetRpmFoc = null;
                int signedIq = dir == 1 ? -val : val;
                _transport.SendCommand(EscProtocol.BuildFocIq(signedIq, sensor));
                SetFeedback(string.Create(CultureInfo.InvariantCulture, $"Chạy FOC Mô-men @ Iq = {signedIq / 1000.0:+0.00;-0.00;0.00} A ({SelectedObserver.Label})"), StatusTone.Info);
                break;

            case DriveControlMode.OpenLoop:
                _targetRpmFoc = null;
                int vqMv = Math.Clamp((int)Math.Round((double)(OpenLoopVqMv ?? 450m)), 100, 4000);
                _transport.SendCommand(EscProtocol.BuildFocOpen(vqMv, val, dir));
                SetFeedback($"Chạy Vòng hở SVPWM @ Vq={vqMv} mV, {val} eRPM", StatusTone.Info);
                break;
        }
    }

    [RelayCommand]
    public void TogglePausePlots()
    {
        IsPlotsPaused = !IsPlotsPaused;
    }

    [RelayCommand]
    public void ClearPlots()
    {
        _tBuf.Clear();
        _rpmBuf.Clear();
        _targetRpmBuf.Clear();
        _itotBuf.Clear();
        _vbusBuf.Clear();
        _iqBuf.Clear();
        _iqRefBuf.Clear();
        _lastLiveSampleT = double.NegativeInfinity;
        SpeedBadge = "--";
        ItotBadge = "--";
        VbusBadge = "--";
        EffortBadge = "--";
        PublishLivePlots();
        Position.ClearPlots();
        Trajectory.ClearPlots();
        SetFeedback("Đã xóa dữ liệu đồ thị", StatusTone.Neutral);
    }

    private void SyncDriveModeUi()
    {
        IsSpeedModeSelected = DriveMode == DriveControlMode.Speed;
        IsPositionModeSelected = DriveMode == DriveControlMode.Position;
        IsTorqueModeSelected = DriveMode == DriveControlMode.Torque;
        IsOpenLoopModeSelected = DriveMode == DriveControlMode.OpenLoop;

        ShowObserverSelector = DriveMode is DriveControlMode.Speed or DriveControlMode.Torque;
        ShowDirectionSelector = DriveMode != DriveControlMode.Position;
        ShowPositionQuickRow = DriveMode == DriveControlMode.Position;
        ShowOpenLoopVqRow = DriveMode == DriveControlMode.OpenLoop;

        switch (DriveMode)
        {
            case DriveControlMode.Speed:
            {
                bool isEnc = SelectedObserver.Mode == FocSensorMode.Mt6701;
                int minRpm = isEnc ? 10 : 300;
                int defRpm = isEnc ? 1000 : OptimizedPresets.FocDefaultRpm;
                int[] presets = isEnc ? OptimizedPresets.FocRpmPresetsEnc : OptimizedPresets.FocRpmPresetsSensorless;
                ConfigureSetpoint("Tốc độ đặt (RPM)", minRpm, 10000, isEnc ? 20 : 100, defRpm,
                    presets.Select(v => ($"{v}", v)).ToArray());
                ProfileNote = isEnc
                    ? "FOC Vòng tốc độ MT6701: 1-14000 RPM, ngoại suy 16 kHz, DOB 15 Hz."
                    : "FOC Sensorless: 300-14000 RPM, Flying Start + Hybrid SMO/Ortega.";
                break;
            }
            case DriveControlMode.Position:
                ConfigureSetpoint("Góc vị trí đặt (deg)", -1080, 1080, 15, OptimizedPresets.FocDefaultPosDeg,
                    OptimizedPresets.FocPosPresetsDeg.Select(v => ($"{v} deg", v)).ToArray());
                ProfileNote = "Vị trí đa vòng 16 kHz (MT6701): 0-90-180-270 CCW, sai số tĩnh <0.2 deg.";
                break;

            case DriveControlMode.Torque:
                ConfigureSetpoint("Dòng mô-men Iq (mA)", 200, 5000, 100, OptimizedPresets.FocDefaultIqMa,
                    OptimizedPresets.FocIqPresetsMa.Select(v => (string.Create(CultureInfo.InvariantCulture, $"{v / 1000.0:0.0}A"), v)).ToArray());
                ProfileNote = "FOC Vòng dòng d-q (BW 350 Hz, Id=0, H6-PR + bù dead-time).";
                break;

            case DriveControlMode.OpenLoop:
                ConfigureSetpoint("Tần số điện (eRPM)", 300, 15000, 200, OptimizedPresets.FocDefaultOpenErpm,
                    OptimizedPresets.FocOpenPresetsErpm.Select(v => ($"{v}", v)).ToArray());
                ProfileNote = "Vòng hở SVPWM (FOC_OPEN): quay cưỡng bức kiểm tra thứ tự 3 pha.";
                break;
        }
    }

    private void ConfigureSetpoint(string title, int min, int max, int step, int defVal, (string Label, int Value)[] chips)
    {
        _syncingSetpoint = true;
        SetpointTitle = title;
        SetpointMinimum = min;
        SetpointMaximum = max;
        SetpointIncrement = step;
        SetpointSliderMin = min;
        SetpointSliderMax = max;
        SetpointValue = defVal;
        SetpointSliderValue = defVal;
        _syncingSetpoint = false;

        for (int i = 0; i < Math.Min(PresetChips.Count, chips.Length); i++)
        {
            PresetChips[i].Label = chips[i].Label;
            PresetChips[i].Value = chips[i].Value;
        }
    }

    private void OnConnectedChanged(ConnectionStateEvent ev)
    {
        IsConnected = ev.Connected;
        IsMockConnected = ev.Connected && _transport.IsMock;
        ConnectButtonText = ev.Connected ? "Ngắt" : "Kết nối";

        if (ev.Connected)
        {
            SafetyStatusText = "Sẵn sàng";
            SafetyStatusTone = StatusTone.Info;
            CanClearFault = false;
            StartPosPolling();
            SetFeedback($"Đã kết nối {ev.PortId} - Đang đồng bộ thông số firmware...", StatusTone.Info);
        }
        else
        {
            StopPosPolling();
            SafetyStatusText = "Chờ kết nối";
            SafetyStatusTone = StatusTone.Neutral;
            CanClearFault = false;
            ResetUiOnDisconnect();
            SetFeedback("Đã ngắt kết nối ESC", StatusTone.Neutral);
        }
    }

    private void ResetUiOnDisconnect()
    {
        _encPresent = false;
        _encCalibrated = false;
        _homeCalibrated = false;
        _standaloneAlignActive = false;
        _sawStandaloneAlignEnc = false;
        _calibCompletedUnsaved = false;

        KpiPrimaryLabel = "TỐC ĐỘ ĐỘNG CƠ";
        KpiPrimaryValue = "0 RPM";
        KpiPrimarySub = "Đặt: -- | Góc: 0.0 deg";
        KpiBusValue = "--.- V";
        KpiBusSub = "P: 0.0 W | VDDA: -- V";
        KpiCurrentValue = "0.00 A";
        KpiCurrentSub = "Iq: +0.00 A | Id: +0.00 A";
        KpiStateText = "CHƯA KẾT NỐI";
        KpiStateTone = StatusTone.Neutral;
        KpiStateSub = "Chờ kết nối STM32F401";

        IsCalibRunning = false;
        CalibStepProgress = 0;
        CalibStatusText = "Chưa Calib";
        CalibStatusTone = StatusTone.Neutral;
        CalibStageText = "Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux, MT6701).";
        EncoderText = "MT6701: --";
        Position.ResetOnDisconnect();
        Trajectory.ResetOnDisconnect();
        Utilities.ResetOnDisconnect();
    }

    private void OnTelemetry(TelemetryFrame tel)
    {
        _lastTelemetry = tel;
        double vbusV = tel.VBusMv / 1000.0;
        double itotA = tel.ITotalMa / 1000.0;
        double powerW = vbusV * itotA;

        if (tel.Mode == EscMode.Fault || tel.FaultMask != 0)
        {
            _standaloneAlignActive = false;
            _sawStandaloneAlignEnc = false;
            string faults = EscProtocol.DecodeFaults(tel.FaultMask);
            SafetyStatusText = $"FAULT: {faults}";
            SafetyStatusTone = StatusTone.Danger;
            CanClearFault = true;
            KpiStateText = "FAULT LATCHED";
            KpiStateTone = StatusTone.Danger;
            KpiStateSub = $"Đã ngắt công suất ({faults})";
        }
        else
        {
            CanClearFault = false;
            if (tel.Mode == EscMode.Idle)
            {
                SafetyStatusText = "IDLE (An toàn)";
                SafetyStatusTone = StatusTone.Success;
                KpiStateText = "IDLE (AN TOÀN)";
                KpiStateTone = StatusTone.Success;
                KpiStateSub = _encCalibrated ? $"MT6701 OK | {_fwVersion}" : $"Chờ lệnh | {_fwVersion}";
                if (_lastFoc is not { State: FocState.ClosedPos or FocState.Step6Pos })
                {
                    KpiPrimaryLabel = "TỐC ĐỘ ĐỘNG CƠ";
                    KpiPrimaryValue = "0 RPM";
                }
            }
            else if (tel.Mode == EscMode.Foc)
            {
                (SafetyStatusText, SafetyStatusTone) = _lastFoc?.State switch
                {
                    FocState.ClosedPos => ("FOC Vị trí", StatusTone.Info),
                    FocState.Step6Pos => ("6-Step MT6701", StatusTone.Warning),
                    FocState.CalCogging => ("Học Cogging", StatusTone.Warning),
                    FocState.Chime => ("Nhạc Chime", StatusTone.Info),
                    _ => ("FOC SVPWM", StatusTone.Info),
                };
            }
        }

        KpiBusValue = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V");
        KpiBusSub = string.Create(CultureInfo.InvariantCulture, $"P: {powerW:0.0} W | VDDA: {tel.VddaMv / 1000.0:0.00} V");
        KpiCurrentValue = string.Create(CultureInfo.InvariantCulture, $"{itotA:0.00} A");

        UpdateSpecRows(tel, vbusV, itotA, powerW);

        if (!IsPlotsPaused)
        {
            PushLivePlotSample(tel, itotA, vbusV);
        }
    }

    private void OnFoc(FocFrame foc)
    {
        _lastFoc = foc;
        Trajectory.OnFocFrame(foc);
        Utilities.OnFocFrame(foc);

        if (_standaloneAlignActive)
        {
            if (foc.State == FocState.AlignEnc)
            {
                _sawStandaloneAlignEnc = true;
            }
            else if (_sawStandaloneAlignEnc && foc.State == FocState.Idle)
            {
                _standaloneAlignActive = false;
                _sawStandaloneAlignEnc = false;
                _transport.SendCommand(EscProtocol.BuildEncInfo());
                _transport.SendCommand(EscProtocol.BuildFocPosInfo());
                SetFeedback("Hoàn tất căn chỉnh MT6701 (FOC_ALIGN) - đã sẵn sàng điều khiển vị trí!", StatusTone.Success);
            }
        }

        KpiCurrentSub = string.Create(
            CultureInfo.InvariantCulture,
            $"Iq: {foc.IqMa / 1000.0:+0.00;-0.00;0.00} A | Id: {foc.IdMa / 1000.0:+0.00;-0.00;0.00} A");

        if (foc.State == FocState.Idle)
        {
            return;
        }

        bool isPosLike = foc.State is FocState.ClosedPos or FocState.Step6Pos;
        if (isPosLike)
        {
            KpiPrimaryLabel = foc.State == FocState.Step6Pos ? "VỊ TRÍ (6-STEP)" : "VỊ TRÍ (FOC)";
            KpiPrimaryValue = string.Create(CultureInfo.InvariantCulture, $"{Position.ActualDeg:0.00} deg");
            KpiPrimarySub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {Position.TargetDeg:0.0} | Sai: {Position.ErrorDeg:+0.00;-0.00;0.00} deg");
        }
        else
        {
            KpiPrimaryLabel = "TỐC ĐỘ ĐỘNG CƠ";
            KpiPrimaryValue = string.Create(CultureInfo.InvariantCulture, $"{foc.Rpm:N0} RPM");
            string tgt = foc.State == FocState.ClosedRpm && _targetRpmFoc is int t
                ? string.Create(CultureInfo.InvariantCulture, $"{t:N0} RPM")
                : "--";
            KpiPrimarySub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {tgt} | Theta_e: {foc.ThetaDeg:0.0} deg");
        }

        (string stLabel, StatusTone tone) = foc.State switch
        {
            FocState.OpenVq => ("FOC: Vòng hở SVPWM", StatusTone.Warning),
            FocState.Align => ("FOC: Định vị trục d", StatusTone.Warning),
            FocState.IfRamp => ("FOC: Tăng tốc I-F", StatusTone.Warning),
            FocState.ClosedIq => ("FOC: Vòng kín Mô-men", StatusTone.Success),
            FocState.ClosedRpm => ("FOC: Vòng kín Tốc độ", StatusTone.Success),
            FocState.ClosedPos => ("FOC: Vị trí đa vòng", StatusTone.Success),
            FocState.Step6Pos => ("6-STEP: Pos P -> Speed PI", StatusTone.Info),
            FocState.IdentRs => ("FOC: Đo Rs & Ls", StatusTone.Warning),
            FocState.IdentFlux => ("FOC: Đo Từ thông", StatusTone.Warning),
            FocState.AlignEnc => ("MT6701: Căn góc 0", StatusTone.Warning),
            FocState.IdSquare => ("FOC: Xung vuông Id", StatusTone.Info),
            FocState.CalCogging => ("FOC: Học Cogging LUT", StatusTone.Warning),
            FocState.Chime => ("CHIME: Phát nhạc 3 bè", StatusTone.Info),
            _ => ($"FOC: {foc.State}", StatusTone.Info),
        };
        KpiStateText = stLabel;
        KpiStateTone = tone;
        string sensorLabel = OptimizedPresets.FocObserverChoices
            .FirstOrDefault(c => c.Mode == foc.SensorMode)?.Label ?? foc.SensorMode.ToString();
        if (foc.State == FocState.Step6Pos)
        {
            KpiStateSub = $"{sensorLabel} | Duty áp hở dòng";
        }
        else
        {
            string lutTag = Trajectory.IsCoggingEnabled ? " | LUT: BẬT" : "";
            KpiStateSub = $"{sensorLabel}{lutTag}";
        }
    }

    private void OnTrajectory(TrajectoryFrame trj)
    {
        Trajectory.OnTrajectoryFrame(trj, IsPlotsPaused);
        Position.OnTrajectorySample(trj, IsPlotsPaused);
        if (_lastFoc is { State: FocState.ClosedPos or FocState.Step6Pos })
        {
            KpiPrimaryValue = string.Create(CultureInfo.InvariantCulture, $"{trj.PosDeg:0.00} deg");
            KpiPrimarySub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {trj.PosRefDeg:0.0} | Sai: {trj.PosErrorDeg:+0.00;-0.00;0.00} deg");
        }
    }

    private void OnResponse(ProtocolResponse resp)
    {
        if (resp.Tag == "PING")
        {
            return;
        }

        Scope.OnResponse(resp);
        Utilities.OnResponse(resp);

        if (EscProtocol.TryParseInfo(resp, out InfoSnapshot info))
        {
            _fwVersion = info.Version;
            Utilities.TelemetryRows[3].CalibValue = info.Calibrated
                ? $"{info.ZeroU}/{info.ZeroV}/{info.ZeroW}/{info.ZeroTot} mV"
                : "Chưa hiệu chuẩn";
            if (info.Calibrated && !_autoCalib.IsRunning && !_calibCompletedUnsaved)
            {
                CalibStatusText = "Đã hiệu chuẩn";
                CalibStatusTone = StatusTone.Success;
                CalibStageText = $"Firmware {info.Version} - đã nạp sẵn thông số hiệu chuẩn.";
            }
        }
        else if (EscProtocol.TryParseFocId(resp, out FocIdSnapshot id))
        {
            RsText = $"Rs: {id.RsMohm} mOhm";
            LsText = $"Ls: {id.LsUh} uH";
            FluxText = $"Flux: {id.FluxUwb} uWb";
            UpdateCompactCalibSummary();
            string src = id.Flags != 0 ? "Đo thực / Flash" : "Mặc định v3.9";
            Utilities.TelemetryRows[0].CalibValue = $"{id.RsMohm} mOhm ({src})";
            Utilities.TelemetryRows[1].CalibValue = $"{id.LsUh} uH ({src})";
            Utilities.TelemetryRows[2].CalibValue = $"{id.FluxUwb} uWb ({src})";
        }
        else if (EscProtocol.TryParseEncInfo(resp, out EncInfoSnapshot enc))
        {
            _encPresent = enc.Present;
            _encCalibrated = enc.Calibrated;
            _encZeroDeg = enc.ZeroDeg;
            _encDir = enc.Direction;
            EncoderText = !enc.Present
                ? "MT6701: Không có"
                : (enc.Calibrated ? $"MT6701: OK ({enc.Direction:+0;-0})" : "MT6701: Chưa Align");
            UpdateCompactCalibSummary();
            UpdateEncAndHomeSpecRow();
        }
        else if (EscProtocol.TryParseHomeInfo(resp, out HomeInfoSnapshot home))
        {
            _homeCalibrated = home.HomeCalibrated;
            _homeDeg = home.HomeDeg;
            Position.OnHomeInfo(home);
            Utilities.SyncBootSongFromHomeInfo(home.BootSongId);
            UpdateEncAndHomeSpecRow();
        }
        else if (EscProtocol.TryParsePosInfo(resp, out PosInfoSnapshot pos))
        {
            int tMs = _lastTelemetry?.TMs ?? 0;
            Position.OnPosInfo(pos, tMs, IsPlotsPaused);
            if (_lastFoc is { State: FocState.ClosedPos or FocState.Step6Pos })
            {
                KpiPrimaryValue = string.Create(CultureInfo.InvariantCulture, $"{pos.PosDeg:0.00} deg");
                KpiPrimarySub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {pos.TargetDeg:0.0} | Sai: {pos.ErrorDeg:+0.00;-0.00;0.00} deg");
            }
        }
        else if (EscProtocol.TryParseCogInfo(resp, out CogInfoSnapshot cog))
        {
            Trajectory.OnCogInfo(cog);
        }
        else if (EscProtocol.TryParseCogBin(resp, out int st, out short[] vals))
        {
            Trajectory.OnCogBin(st, vals);
        }
        else if (resp.Ok && resp.Tag == "FOC_COG_EN")
        {
            _transport.SendCommand(EscProtocol.BuildFocCogInfo());
        }
        else if (resp.Ok && resp.Tag == "FOC_SAVE")
        {
            _calibCompletedUnsaved = false;
            if (!_autoCalib.IsRunning)
            {
                CalibStageText = $"Firmware {_fwVersion} - đã lưu thông số vào Flash Sector 5.";
            }
        }
        else if (resp.Ok && (resp.Tag == "FOC_LOAD" || resp.Tag == "FOC_NVM_RESET"))
        {
            _calibCompletedUnsaved = false;
            Position.MarkPidSyncNeeded();
        }
        else if (!resp.Ok && resp.Tag == "FOC_ALIGN_REJECT")
        {
            _standaloneAlignActive = false;
            _sawStandaloneAlignEnc = false;
            SetFeedback("Từ chối căn chỉnh MT6701 (FOC_ALIGN_REJECT) - hãy dừng về IDLE và kiểm tra cảm biến.", StatusTone.Warning);
        }
        else if (!resp.Ok && resp.Tag is not ("UNKNOWN" or "CAP_NOT_READY" or "NO_SCOPE") &&
                 !resp.Tag.StartsWith("CAP_", StringComparison.Ordinal) &&
                 !resp.Tag.StartsWith("NVM_", StringComparison.Ordinal))
        {
            SetFeedback($"Phản hồi ESC: {resp.Tag}", StatusTone.Warning);
        }
    }

    private void UpdateSpecRows(TelemetryFrame tel, double vbusV, double itotA, double powerW)
    {
        var rows = Utilities.TelemetryRows;
        string tgt = _targetRpmFoc is int t ? string.Create(CultureInfo.InvariantCulture, $"{t:N0}") : "--";
        int rpm = _lastFoc?.Rpm ?? 0;
        rows[0].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{rpm:N0} / {tgt} RPM");
        rows[1].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{Position.ActualDeg:0.00} deg (Sai {Position.ErrorDeg:+0.00;-0.00;0.00})");
        rows[2].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V / {powerW:0.0} W");
        rows[3].MeasuredValue = string.Create(
            CultureInfo.InvariantCulture,
            $"{itotA:0.00} A ({tel.IuMa / 1000.0:+0.0;-0.0;0.0}/{tel.IvMa / 1000.0:+0.0;-0.0;0.0}/{tel.IwMa / 1000.0:+0.0;-0.0;0.0})");
        if (_lastFoc is { } foc)
        {
            rows[4].MeasuredValue = string.Create(
                CultureInfo.InvariantCulture,
                $"Id:{foc.IdMa / 1000.0:+0.00;-0.00;0.00} Iq:{foc.IqMa / 1000.0:+0.00;-0.00;0.00} A | Vq:{foc.VqMv / 1000.0:+0.00;-0.00;0.00} V");
        }

        string faultTxt = EscProtocol.DecodeFaults(tel.FaultMask);
        string cogTag = Trajectory.IsCoggingValid
            ? (Trajectory.IsCoggingEnabled ? "LUT BẬT" : "LUT TẮT")
            : "Chưa học LUT";
        rows[5].CalibValue = tel.FaultMask == 0 ? $"{cogTag} - 0 lỗi" : $"FAULT: {faultTxt}";
    }

    private void UpdateEncAndHomeSpecRow()
    {
        string encPart = !_encPresent
            ? "Không gắn MT6701"
            : (_encCalibrated
                ? string.Create(CultureInfo.InvariantCulture, $"Zero {_encZeroDeg:0.0} deg (dir {_encDir:+0;-0})")
                : "Có MT6701 (Chưa Align)");
        string homePart = _homeCalibrated
            ? string.Create(CultureInfo.InvariantCulture, $"Home {_homeDeg:0.0} deg")
            : "Chưa đặt Home";
        Utilities.TelemetryRows[4].CalibValue = $"{encPart} | {homePart}";
    }

    private void UpdateCompactCalibSummary()
    {
        CalibCompactSummary = $"{RsText} | {LsText} | {EncoderText}";
    }

    private void PushLivePlotSample(TelemetryFrame tel, double itotA, double vbusV)
    {
        double tS = tel.TMs * 0.001;
        if (_tBuf.Count > 0 && tS < _lastLiveSampleT)
        {
            _tBuf.Clear();
            _rpmBuf.Clear();
            _targetRpmBuf.Clear();
            _itotBuf.Clear();
            _vbusBuf.Clear();
            _iqBuf.Clear();
            _iqRefBuf.Clear();
        }
        _lastLiveSampleT = tS;

        double rpm = _lastFoc?.Rpm ?? 0.0;
        double tgtRpm = _lastFoc?.State == FocState.ClosedRpm ? (_targetRpmFoc ?? 0.0) : 0.0;
        double iq = (_lastFoc?.IqMa ?? 0) * 0.001;
        double iqRef = (_lastFoc?.IqRefMa ?? 0) * 0.001;

        SpeedBadge = string.Create(CultureInfo.InvariantCulture, $"{(int)Math.Round(rpm):N0} RPM");
        ItotBadge = string.Create(CultureInfo.InvariantCulture, $"{itotA:0.00} A");
        VbusBadge = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V");
        EffortBadge = string.Create(CultureInfo.InvariantCulture, $"{iq:+0.00;-0.00;0.00} A");

        EnqueueBounded(_tBuf, tS);
        EnqueueBounded(_rpmBuf, rpm);
        EnqueueBounded(_targetRpmBuf, tgtRpm);
        EnqueueBounded(_itotBuf, itotA);
        EnqueueBounded(_vbusBuf, vbusV);
        EnqueueBounded(_iqBuf, iq);
        EnqueueBounded(_iqRefBuf, iqRef);

        PublishLivePlots();
    }

    private void PublishLivePlots()
    {
        double[] tArr = [.. _tBuf];
        SpeedPlot = new PlotSeriesData(tArr, [.. _rpmBuf], [.. _targetRpmBuf], 500.0, false, SpeedColor, TargetColor, "RPM thực", "RPM đặt", "Thời gian (s)", "RPM");
        ItotPlot = new PlotSeriesData(tArr, [.. _itotBuf], null, 0.6, true, ItotColor, null, "I_Total", null, "Thời gian (s)", "Ampe (A)");
        VbusPlot = new PlotSeriesData(tArr, [.. _vbusBuf], null, 0.6, false, VbusColor, null, "V_bus", null, "Thời gian (s)", "Volt (V)");
        EffortPlot = new PlotSeriesData(tArr, [.. _iqBuf], [.. _iqRefBuf], 0.8, false, IqColor, IqRefColor, "Iq thực", "Iq đặt", "Thời gian (s)", "Ampe (A)");
    }

    private void OnCalibStage(CalibStageEvent ev)
    {
        CalibStepProgress = ev.StepIndex;
        CalibStageText = ev.Message;
        CalibStatusText = $"Bước {ev.StepIndex}/{ev.TotalSteps}";
        CalibStatusTone = StatusTone.Warning;
        SetFeedback(ev.Message, StatusTone.Info);
    }

    private void OnCalibCompleted(CalibResult res)
    {
        IsCalibRunning = false;
        _calibCompletedUnsaved = true;
        Position.MarkPidSyncNeeded();
        _encPresent = res.EncPresent;
        _encCalibrated = res.EncCalibrated;
        _encZeroDeg = res.EncZeroMdeg / 1000.0;
        _encDir = res.EncDir;

        CalibStepProgress = AutoCalibCoordinator.TotalSteps;
        bool fluxIdOk = !res.FocIdentSupported || (res.IdFlags & 0x04) != 0;
        CalibStatusText = fluxIdOk ? "Đã hiệu chuẩn" : "Calib (Cảnh báo Flux)";
        CalibStatusTone = fluxIdOk ? StatusTone.Success : StatusTone.Warning;

        CalibStageText = !fluxIdOk
            ? "Cảnh báo: bước nhận dạng Flux chưa hoàn tất - kiểm tra động cơ rồi chạy lại."
            : (res.EncCalibrated
                ? "Hoàn tất 5 bước (0A, Rs, Ls, Flux, MT6701) - nhấn Lưu Flash để giữ!"
                : "Hoàn tất hiệu chuẩn Sensorless FOC - nhấn Lưu Flash để giữ!");
        RsText = $"Rs: {res.RsMohm} mOhm";
        LsText = $"Ls: {res.LsUh} uH";
        FluxText = $"Flux: {res.FluxUwb} uWb";
        EncoderText = res.EncPresent
            ? (res.EncCalibrated ? $"MT6701: OK ({res.EncDir:+0;-0})" : "MT6701: Có")
            : "Sensorless";
        UpdateCompactCalibSummary();
        UpdateEncAndHomeSpecRow();

        Utilities.TelemetryRows[0].CalibValue = $"{res.RsMohm} mOhm (Đo thực)";
        Utilities.TelemetryRows[1].CalibValue = $"{res.LsUh} uH (Đo thực)";
        Utilities.TelemetryRows[2].CalibValue = $"{res.FluxUwb} uWb (Đo thực)";
        Utilities.TelemetryRows[3].CalibValue = $"{res.ZeroU}/{res.ZeroV}/{res.ZeroW}/{res.ZeroTot} mV";

        SetFeedback("Auto Calib hoàn tất - Sẵn sàng chạy Tốc độ, Vị trí, Quỹ đạo & 6-Step", StatusTone.Success);
    }

    private void OnCalibFailed(string reason)
    {
        IsCalibRunning = false;
        CalibStepProgress = 0;
        CalibStatusText = "Lỗi Calib";
        CalibStatusTone = StatusTone.Danger;
        CalibStageText = reason;
        SetFeedback(reason, StatusTone.Danger);
    }

    private void OnCalibCancelled()
    {
        IsCalibRunning = false;
        CalibStepProgress = 0;
        CalibStatusText = "Đã hủy";
        CalibStatusTone = StatusTone.Neutral;
        CalibStageText = "Đã hủy Auto Calib - Động cơ ở trạng thái an toàn.";
        SetFeedback("Đã hủy Auto Calib", StatusTone.Warning);
    }

    private void StartPosPolling()
    {
        StopPosPolling();
        // Lock-free 10 Hz mechanical position polling for real-time 360 deg dial & IDLE hand-turn tracking
        _posPollSub = Observable.Interval(TimeSpan.FromMilliseconds(100), _timeProvider)
            .Subscribe(_ => RunOnUi(() =>
            {
                if (!IsConnected || IsCalibRunning || Scope.IsBusy || Trajectory.IsReadingCoggingLut)
                {
                    return;
                }
                if (_lastFoc is { State: FocState.Step6Pos or FocState.CalCogging or FocState.IdSquare or FocState.Chime })
                {
                    return;
                }
                _transport.SendCommand(EscProtocol.BuildFocPosInfo());
            }));
    }

    private void StopPosPolling()
    {
        _posPollSub?.Dispose();
        _posPollSub = null;
    }

    private void SetFeedback(string message, StatusTone tone)
    {
        FeedbackText = message;
        FeedbackTone = tone;
    }

    private static void EnqueueBounded(Queue<double> q, double val)
    {
        if (q.Count >= PlotWindow)
        {
            q.Dequeue();
        }
        q.Enqueue(val);
    }

    private static PlotSeriesData MakeEmptyPlot(
        Color primary, Color? refColor, string pLabel, string? rLabel,
        string xLabel, string yLabel, double minSpan, bool floorZero)
        => new([], [], null, minSpan, floorZero, primary, refColor, pLabel, rLabel, xLabel, yLabel);

    private static void RunOnUi(Action action)
    {
        if (Dispatcher.UIThread.CheckAccess())
        {
            action();
        }
        else
        {
            Dispatcher.UIThread.Post(action);
        }
    }

    public void Dispose()
    {
        StopPosPolling();
        _subscriptions.Dispose();
        _autoCalib.Dispose();
        Position.Dispose();
        Trajectory.Dispose();
        Scope.Dispose();
    }
}

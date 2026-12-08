using System.Collections.ObjectModel;
using System.Globalization;
using Avalonia.Media;
using Avalonia.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscStudio.Controls;
using EscStudio.Core;
using R3;

namespace EscStudio.ViewModels;

public sealed partial class PresetChipItem : ObservableObject
{
    private readonly Action<int> _apply;

    public PresetChipItem(string label, int value, Action<int> apply)
    {
        _label = label;
        Value = value;
        _apply = apply;
        SelectCommand = new RelayCommand(() => _apply(Value));
    }

    [ObservableProperty]
    private string _label;

    public int Value { get; set; }
    public IRelayCommand SelectCommand { get; }
}

public sealed record ScopeDecimChoice(string Label, int Decim);
public sealed record ScopeTrigChoice(string Label, ScopeTrigger Trig);
public sealed record ScopeAvgChoice(string Label, int Avg);

public sealed partial class MainViewModel : ObservableObject, IDisposable
{
    private const int PlotWindow = 250;

    private static readonly Color SpeedColor = Color.Parse("#0052CC");
    private static readonly Color TargetColor = Color.Parse("#64748B");
    private static readonly Color ItotColor = Color.Parse("#DC2626");
    private static readonly Color VbusColor = Color.Parse("#6D28D9");
    private static readonly Color IqColor = Color.Parse("#15803D");
    private static readonly Color IqRefColor = Color.Parse("#D97706");
    private static readonly Color DutyColor = Color.Parse("#D97706");
    private static readonly Color PhaseUColor = Color.Parse("#2563EB");
    private static readonly Color PhaseVColor = Color.Parse("#15803D");
    private static readonly Color PhaseWColor = Color.Parse("#D97706");
    private static readonly Color FftColor = Color.Parse("#0047B3");

    private readonly IEscTransport _transport;
    private readonly AutoCalibCoordinator _autoCalib;
    private readonly TimeProvider _timeProvider;
    private readonly IDisposable _subscriptions;

    // 20 Hz Telemetry ring buffers
    private readonly Queue<double> _tBuf = new(PlotWindow + 4);
    private readonly Queue<double> _rpmBuf = new(PlotWindow + 4);
    private readonly Queue<double> _targetRpmBuf = new(PlotWindow + 4);
    private readonly Queue<double> _itotBuf = new(PlotWindow + 4);
    private readonly Queue<double> _vbusBuf = new(PlotWindow + 4);
    private readonly Queue<double> _tEffBuf = new(PlotWindow + 4);
    private readonly Queue<double> _effBuf = new(PlotWindow + 4);
    private readonly Queue<double> _effRefBuf = new(PlotWindow + 4);

    // 16 kHz Scope capture state
    private readonly SortedDictionary<int, ScopeSample> _scopeByIdx = new();
    private IDisposable? _scopePollSub;
    private IDisposable? _scopeRepairSub;
    private int _expectedScopeCount = EscProtocol.ScopeLen;
    private int _repairRounds;
    private double _scopeFsHz = 16000.0;

    private TelemetryFrame? _lastTelemetry;
    private SensorlessFrame? _lastSensorless;
    private FocFrame? _lastFoc;
    private int? _targetRpmFoc;
    private bool _presetsPushedFoc;
    private bool _presetsPushedStep6;
    private bool _syncingSetpoint;
    private string _encSummary = "Chưa kiểm tra";

    public MainViewModel(
        IEscTransport transport,
        AutoCalibCoordinator? autoCalib = null,
        TimeProvider? timeProvider = null)
    {
        _transport = transport;
        _timeProvider = timeProvider ?? TimeProvider.System;
        _autoCalib = autoCalib ?? new AutoCalibCoordinator(transport, _timeProvider);

        Ports = [];
        LoadPresets = new ObservableCollection<LoadPresetChoice>(EscBoardSimulator.AllLoadChoices);
        _selectedLoadPreset = LoadPresets.First(c => c.Preset == LoadPreset.A2212Motor);
        ObserverChoices = new ObservableCollection<OptimizedPresets.ObserverChoice>(OptimizedPresets.FocObserverChoices);
        _selectedObserver = ObserverChoices[0];

        DecimChoices =
        [
            new("16 kHz", 1),
            new("8 kHz", 2),
            new("4 kHz", 4),
        ];
        _selectedDecim = DecimChoices[0];

        TrigChoices =
        [
            new("Theta=0", ScopeTrigger.Theta0),
            new("Tức thì", ScopeTrigger.Immed),
            new("Bước nhảy", ScopeTrigger.Step),
        ];
        _selectedTrig = TrigChoices[0];

        AvgChoices =
        [
            new("1x Raw", 1),
            new("2x Avg", 2),
            new("4x Avg", 4),
            new("8x Avg", 8),
        ];
        _selectedAvg = AvgChoices[0];

        PresetChips =
        [
            new("1000", 1000, v => SetSetpoint(v)),
            new("2500", 2500, v => SetSetpoint(v)),
            new("4000", 4000, v => SetSetpoint(v)),
            new("6000", 6000, v => SetSetpoint(v)),
        ];

        TelemetryRows =
        [
            new("Tốc độ (Thực / Đặt)", "--", "Điện trở pha (Rs)", "105 mOhm (Mặc định)"),
            new("Nguồn Bus (V_bus / P_in)", "--", "Điện cảm pha (Ls)", "25 uH (Mặc định)"),
            new("Dòng tổng & 3 pha (Iu/Iv/Iw)", "--", "Từ thông nam châm (psi_f)", "895 uWb (Mặc định)"),
            new("Điều khiển (Id/Iq hoặc Duty)", "--", "Offset 0A (INA240)", "Chưa hiệu chuẩn"),
            new("Điện áp d-q hoặc ZCD", "--", "MT6701 & Bảo vệ", "Chưa kiểm tra - 0 lỗi"),
        ];

        _speedPlot = MakeEmptyPlot(SpeedColor, TargetColor, "RPM thực", "RPM đặt", "Thời gian (s)", "RPM", 500.0, true);
        _itotPlot = MakeEmptyPlot(ItotColor, null, "I_Total", null, "Thời gian (s)", "Ampe (A)", 0.6, true);
        _vbusPlot = MakeEmptyPlot(VbusColor, null, "V_bus", null, "Thời gian (s)", "Volt (V)", 0.6, false);
        _effortPlot = MakeEmptyPlot(IqColor, IqRefColor, "Iq thực", "Iq đặt", "Thời gian (s)", "Ampe (A)", 0.8, false);

        _iuPlot = MakeEmptyPlot(PhaseUColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _ivPlot = MakeEmptyPlot(PhaseVColor, null, "Iv", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _iwPlot = MakeEmptyPlot(PhaseWColor, null, "Iw", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _fftPlot = MakeEmptyPlot(FftColor, null, "Phổ Iu", null, "Tần số (kHz)", "Biên độ (A)", 0.4, true, fixedXMax: 4.0);

        var bag = Disposable.CreateBuilder();
        _transport.ConnectedChanged.Subscribe(e => RunOnUi(() => OnConnectedChanged(e))).AddTo(ref bag);
        _transport.TelemetryReceived.Subscribe(f => RunOnUi(() => OnTelemetry(f))).AddTo(ref bag);
        _transport.SensorlessReceived.Subscribe(f => RunOnUi(() => OnSensorless(f))).AddTo(ref bag);
        _transport.FocReceived.Subscribe(f => RunOnUi(() => OnFoc(f))).AddTo(ref bag);
        _transport.ScopeSampleReceived.Subscribe(s => RunOnUi(() => OnScopeSample(s))).AddTo(ref bag);
        _transport.ResponseReceived.Subscribe(r => RunOnUi(() => OnResponse(r))).AddTo(ref bag);

        _autoCalib.StageChanged.Subscribe(e => RunOnUi(() => OnCalibStage(e))).AddTo(ref bag);
        _autoCalib.Completed.Subscribe(r => RunOnUi(() => OnCalibCompleted(r))).AddTo(ref bag);
        _autoCalib.Failed.Subscribe(msg => RunOnUi(() => OnCalibFailed(msg))).AddTo(ref bag);
        _autoCalib.Cancelled.Subscribe(_ => RunOnUi(OnCalibCancelled)).AddTo(ref bag);
        _subscriptions = bag.Build();

        SyncAlgoUi();
        RefreshPorts();
    }

    public IEscTransport Transport => _transport;
    public AutoCalibCoordinator AutoCalib => _autoCalib;
    public TelemetryFrame? LastTelemetry => _lastTelemetry;
    public SensorlessFrame? LastSensorless => _lastSensorless;
    public FocFrame? LastFoc => _lastFoc;
    public int ScopeSampleCount => _scopeByIdx.Count;

    public ObservableCollection<PortEntry> Ports { get; }
    public ObservableCollection<LoadPresetChoice> LoadPresets { get; }
    public ObservableCollection<OptimizedPresets.ObserverChoice> ObserverChoices { get; }
    public ObservableCollection<ScopeDecimChoice> DecimChoices { get; }
    public ObservableCollection<ScopeTrigChoice> TrigChoices { get; }
    public ObservableCollection<ScopeAvgChoice> AvgChoices { get; }
    public ObservableCollection<PresetChipItem> PresetChips { get; }
    public ObservableCollection<TelemetryRowItem> TelemetryRows { get; }

    // TopBar State
    [ObservableProperty] private PortEntry? _selectedPort;
    [ObservableProperty] private LoadPresetChoice _selectedLoadPreset;
    [ObservableProperty] private decimal? _mockVbusVolts = 12.0m;
    [ObservableProperty] private bool _isConnected;
    [ObservableProperty] private bool _isMockConnected;
    [ObservableProperty] private bool _canClearFault;
    [ObservableProperty] private string _connectButtonText = "Kết nối";
    [ObservableProperty] private string _safetyStatusText = "Chờ kết nối";
    [ObservableProperty] private StatusTone _safetyStatusTone = StatusTone.Neutral;

    // Auto-Calib Card State
    [ObservableProperty] private bool _isCalibRunning;
    [ObservableProperty] private bool _isCalibExpanded = true;
    [ObservableProperty] private string _calibToggleText = "Thu gọn";
    [ObservableProperty] private string _calibStatusText = "Chưa Calib";
    [ObservableProperty] private StatusTone _calibStatusTone = StatusTone.Neutral;
    [ObservableProperty] private double _calibStepProgress;
    [ObservableProperty] private string _calibStageText = "Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux).";
    [ObservableProperty] private string _rsText = "Rs: -- mOhm";
    [ObservableProperty] private string _lsText = "Ls: -- uH";
    [ObservableProperty] private string _fluxText = "Flux: -- uWb";
    [ObservableProperty] private string _encoderText = "MT6701: --";
    [ObservableProperty] private string _calibCompactSummary = "Rs: -- mOhm | Ls: -- uH | Flux: -- uWb";

    // Drive Card State
    [ObservableProperty] private bool _isFocSelected = true;
    [ObservableProperty] private bool _isStep6Selected;
    [ObservableProperty] private bool _isSpeedModeSelected = true;
    [ObservableProperty] private bool _isSecondaryModeSelected;
    [ObservableProperty] private string _secondaryModeLabel = "Mô-men (Iq)";
    [ObservableProperty] private bool _isDirectionCw = true;
    [ObservableProperty] private bool _isDirectionCcw;
    [ObservableProperty] private OptimizedPresets.ObserverChoice _selectedObserver;
    [ObservableProperty] private string _setpointTitle = "Tốc độ đặt (FOC)";
    [ObservableProperty] private decimal _setpointMinimum = 500m;
    [ObservableProperty] private decimal _setpointMaximum = 10000m;
    [ObservableProperty] private decimal _setpointIncrement = 100m;
    [ObservableProperty] private decimal? _setpointValue = 2500m;
    [ObservableProperty] private double _setpointSliderMin = 500.0;
    [ObservableProperty] private double _setpointSliderMax = 10000.0;
    [ObservableProperty] private double _setpointSliderValue = 2500.0;
    [ObservableProperty] private string _setpointUnitSuffix = "RPM";
    [ObservableProperty] private string _profileNote = "FOC v3.5: 16 kHz HW-ADC, Ref-DT + H6-PR + DOB.";

    // KPI Row State
    [ObservableProperty] private string _kpiSpeedValue = "0 RPM";
    [ObservableProperty] private string _kpiSpeedSub = "Đặt: -- | eRPM: 0";
    [ObservableProperty] private string _kpiBusValue = "--.- V";
    [ObservableProperty] private string _kpiBusSub = "P: 0.0 W | VDDA: -- V";
    [ObservableProperty] private string _kpiCurrentValue = "0.00 A";
    [ObservableProperty] private string _kpiCurrentSub = "Iq: +0.00 A | Id: +0.00 A";
    [ObservableProperty] private string _kpiStateText = "IDLE (CHỜ LỆNH)";
    [ObservableProperty] private StatusTone _kpiStateTone = StatusTone.Neutral;
    [ObservableProperty] private string _kpiStateSub = "Thuật toán: Chưa chạy";

    // Tabs & Plots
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
    [ObservableProperty] private string _effortTitle = "Dòng mô-men Iq (A)";
    [ObservableProperty] private string _effortBadge = "--";

    // 16 kHz Scope State
    [ObservableProperty] private ScopeDecimChoice _selectedDecim;
    [ObservableProperty] private ScopeTrigChoice _selectedTrig;
    [ObservableProperty] private ScopeAvgChoice _selectedAvg;
    [ObservableProperty] private string _scopeStatusText = "IDLE";
    [ObservableProperty] private StatusTone _scopeStatusTone = StatusTone.Neutral;
    [ObservableProperty] private string _isrPerfText = "ISR: -- us";
    [ObservableProperty] private string _thdSummaryText = "THD: --% | f1: -- Hz | H5/H7: --/--";
    [ObservableProperty] private PlotSeriesData _iuPlot;
    [ObservableProperty] private PlotSeriesData _ivPlot;
    [ObservableProperty] private PlotSeriesData _iwPlot;
    [ObservableProperty] private PlotSeriesData _fftPlot;
    [ObservableProperty] private string _iuPeakBadge = "--";
    [ObservableProperty] private string _ivPeakBadge = "--";
    [ObservableProperty] private string _iwPeakBadge = "--";
    [ObservableProperty] private string _fftThdBadge = "--";

    // Footer Feedback
    [ObservableProperty] private string _feedbackText = "Sẵn sàng - Chọn cổng rồi nhấn Kết nối";
    [ObservableProperty] private StatusTone _feedbackTone = StatusTone.Neutral;

    public bool CanRunCalibOrDrive => IsConnected && !IsCalibRunning;
    public bool IsDisconnected => !IsConnected;
    public bool IsCalibCollapsed => !IsCalibExpanded;
    public string ActiveAlgorithmKey => IsFocSelected ? "foc" : "step6";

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
        decimal rounded = Math.Clamp((decimal)Math.Round(value), SetpointMinimum, SetpointMaximum);
        SetpointValue = rounded;
        _syncingSetpoint = false;
    }

    partial void OnSelectedAvgChanged(ScopeAvgChoice value)
    {
        if (value is not null && value.Avg > 1 && SelectedTrig.Trig != ScopeTrigger.Theta0)
        {
            SelectedTrig = TrigChoices.First(c => c.Trig == ScopeTrigger.Theta0);
        }
    }

    partial void OnSelectedTrigChanged(ScopeTrigChoice value)
    {
        if (value is not null && value.Trig != ScopeTrigger.Theta0 && SelectedAvg.Avg > 1)
        {
            SelectedAvg = AvgChoices[0];
        }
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
        _transport.SendCommand(EscProtocol.BuildInfo());
    }

    public void Disconnect()
    {
        StopScopePolling();
        if (_autoCalib.IsRunning)
        {
            _autoCalib.Cancel();
        }
        _transport.Disconnect();
    }

    [RelayCommand]
    public void TriggerEstop()
    {
        StopScopePolling();
        if (_autoCalib.IsRunning)
        {
            _autoCalib.Cancel();
        }
        _transport.SendCommand(EscProtocol.BuildStop());
        SetFeedback("Đã gửi lệnh dừng an toàn (STOP / E-STOP)", StatusTone.Warning);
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
        if (_autoCalib.Start())
        {
            IsCalibRunning = true;
        }
    }

    [RelayCommand]
    public void SelectAlgorithm(string algo)
    {
        if (algo is not ("step6" or "foc"))
        {
            return;
        }
        IsFocSelected = algo == "foc";
        IsStep6Selected = algo == "step6";
        IsSpeedModeSelected = true;
        IsSecondaryModeSelected = false;
        SyncAlgoUi();
        ClearEffortSeriesUi();
    }

    [RelayCommand]
    public void SelectControlMode(string mode)
    {
        if (mode == "speed")
        {
            IsSpeedModeSelected = true;
            IsSecondaryModeSelected = false;
        }
        else
        {
            IsSpeedModeSelected = false;
            IsSecondaryModeSelected = true;
        }
        SyncSetpointRange();
    }

    [RelayCommand]
    public void SelectDirection(string dir)
    {
        bool ccw = dir == "ccw";
        IsDirectionCw = !ccw;
        IsDirectionCcw = ccw;
    }

    public void SetSetpoint(int value)
    {
        decimal clamped = Math.Clamp(value, SetpointMinimum, SetpointMaximum);
        SetpointValue = clamped;
    }

    [RelayCommand]
    public void StartMotor()
    {
        int val = (int)Math.Round(SetpointValue ?? SetpointMinimum);
        int direction = IsDirectionCcw ? 1 : 0;

        if (IsStep6Selected)
        {
            EnsureStoppedBeforeModeSwitch(EscMode.Sensorless);
            EnsureStep6Presets();
            EffortTitle = "Mức ga Duty (%)";
            if (IsSpeedModeSelected)
            {
                _transport.SendCommand(EscProtocol.BuildSlRpm(val, direction));
                SetFeedback($"Chạy 6-Step Speed PI @ {val} RPM", StatusTone.Info);
            }
            else
            {
                _transport.SendCommand(EscProtocol.BuildSlStart(val, direction));
                SetFeedback($"Chạy 6-Step Duty @ {val / 10.0:F1}%", StatusTone.Info);
            }
            return;
        }

        EnsureStoppedBeforeModeSwitch(EscMode.Foc);
        EnsureFocPresets();
        FocSensorMode sensor = SelectedObserver.Mode;
        EffortTitle = "Dòng mô-men Iq (A)";
        if (IsSpeedModeSelected)
        {
            _targetRpmFoc = val;
            _transport.SendCommand(EscProtocol.BuildFocRpm(val, direction, sensor));
            SetFeedback($"Chạy FOC Speed PI @ {val} RPM", StatusTone.Info);
        }
        else
        {
            _targetRpmFoc = null;
            int signedIq = direction == 1 ? -val : val;
            _transport.SendCommand(EscProtocol.BuildFocIq(signedIq, sensor));
            SetFeedback(string.Create(CultureInfo.InvariantCulture, $"Chạy FOC Torque @ Iq={signedIq / 1000.0:+0.00;-0.00;0.00} A"), StatusTone.Info);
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
        _tEffBuf.Clear();
        _effBuf.Clear();
        _effRefBuf.Clear();

        SpeedBadge = "--";
        ItotBadge = "--";
        VbusBadge = "--";
        EffortBadge = "--";
        PublishLivePlots();
        SetFeedback("Đã xóa dữ liệu đồ thị", StatusTone.Neutral);
    }

    [RelayCommand]
    public void CaptureScope()
    {
        int decim = SelectedDecim.Decim;
        ScopeTrigger trig = SelectedTrig.Trig;
        int avg = SelectedAvg.Avg;
        if (avg > 1 && trig != ScopeTrigger.Theta0)
        {
            trig = ScopeTrigger.Theta0;
            SelectedTrig = TrigChoices.First(c => c.Trig == ScopeTrigger.Theta0);
        }

        _scopeFsHz = 16000.0 / Math.Max(1, decim);
        _scopeByIdx.Clear();
        _expectedScopeCount = EscProtocol.ScopeLen;
        _repairRounds = 0;

        ScopeStatusText = avg > 1 ? $"Đang chụp {avg}x..." : "Đang chụp...";
        ScopeStatusTone = StatusTone.Warning;

        _transport.SendCommand(EscProtocol.BuildFocCap(decim, trig, avg));
        _transport.SendCommand(EscProtocol.BuildFocCapStat());
        StartScopePolling();
    }

    public void OnScopeDumpDone(int expectedCount = EscProtocol.ScopeLen)
    {
        StopScopePolling();
        _expectedScopeCount = expectedCount;

        var missing = new List<int>();
        for (int i = 0; i < expectedCount; i++)
        {
            if (!_scopeByIdx.ContainsKey(i))
            {
                missing.Add(i);
            }
        }
        if (missing.Count > 0 && _repairRounds < 3)
        {
            _repairRounds++;
            ScopeStatusText = $"Bù {missing.Count} mẫu...";
            ScopeStatusTone = StatusTone.Warning;
            ArmScopeRepairTimeout();
            int limit = Math.Min(missing.Count, 24);
            for (int j = 0; j < limit; j++)
            {
                _transport.SendCommand(EscProtocol.BuildFocCapGet(missing[j]));
            }
            return;
        }
        RenderScopeData();
    }

    public void InjectDroppedScopeIndicesForTest(params int[] droppedIndices)
    {
        foreach (int idx in droppedIndices)
        {
            _scopeByIdx.Remove(idx);
        }
        _repairRounds = 0;
        OnScopeDumpDone(EscProtocol.ScopeLen);
    }

    private void SyncAlgoUi()
    {
        bool foc = IsFocSelected;
        SecondaryModeLabel = foc ? "Mô-men (Iq)" : "Mức ga (Duty %)";
        EffortTitle = foc ? "Dòng mô-men Iq (A)" : "Mức ga Duty (%)";
        ProfileNote = foc
            ? "FOC v3.5: 16 kHz HW-ADC, Ref-DT + H6-PR + DOB."
            : "6-Step v2.5: 20 kHz PWM + ZCD, Adv 10 deg, IMC PI.";
        SyncSetpointRange();
    }

    private void SyncSetpointRange()
    {
        if (IsStep6Selected && IsSpeedModeSelected)
        {
            ConfigureSetpoint("Tốc độ đặt (6-Step)", 800, 6500, 100, OptimizedPresets.Step6DefaultRpm, "RPM",
                OptimizedPresets.Step6RpmPresets.Select(v => ($"{v}", v)).ToArray());
        }
        else if (IsStep6Selected)
        {
            ConfigureSetpoint("Mức ga Duty (0.1%)", 80, 600, 10, OptimizedPresets.Step6DefaultDutyPm, "pm",
                OptimizedPresets.Step6DutyPresetsPm.Select(v => ($"{v / 10}%", v)).ToArray());
        }
        else if (IsSpeedModeSelected)
        {
            ConfigureSetpoint("Tốc độ đặt (FOC)", 500, 10000, 100, OptimizedPresets.FocDefaultRpm, "RPM",
                OptimizedPresets.FocRpmPresets.Select(v => ($"{v}", v)).ToArray());
        }
        else
        {
            ConfigureSetpoint("Dòng mô-men Iq", 200, 5000, 100, OptimizedPresets.FocDefaultIqMa, "mA",
                OptimizedPresets.FocIqPresetsMa.Select(v => (string.Create(CultureInfo.InvariantCulture, $"{v / 1000.0:0.0}A"), v)).ToArray());
        }
    }

    private void ConfigureSetpoint(
        string title,
        int min,
        int max,
        int step,
        int defVal,
        string unitSuffix,
        (string Label, int Value)[] chips)
    {
        _syncingSetpoint = true;
        SetpointTitle = title;
        SetpointUnitSuffix = unitSuffix;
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

    private void ClearEffortSeriesUi()
    {
        _tEffBuf.Clear();
        _effBuf.Clear();
        _effRefBuf.Clear();
        EffortBadge = "--";
        PublishLivePlots();
    }

    private void EnsureStoppedBeforeModeSwitch(EscMode desiredMode)
    {
        if (_lastTelemetry is { } tel && tel.Mode != EscMode.Idle && tel.Mode != desiredMode)
        {
            _transport.SendCommand(EscProtocol.BuildStop());
        }
    }

    private void EnsureStep6Presets()
    {
        if (_presetsPushedStep6)
        {
            return;
        }
        foreach (string f in OptimizedPresets.BuildOptimized6StepFrames())
        {
            _transport.SendCommand(f);
        }
        _presetsPushedStep6 = true;
    }

    private void EnsureFocPresets()
    {
        if (_presetsPushedFoc)
        {
            return;
        }
        CalibResult? res = _autoCalib.LastResult;
        int rs = res?.RsMohm ?? OptimizedPresets.FocDefaultRsMohm;
        int ls = res?.LsUh ?? OptimizedPresets.FocDefaultLsUh;
        int fl = res?.FluxUwb ?? OptimizedPresets.FocDefaultFluxUwb;
        foreach (string f in OptimizedPresets.BuildOptimizedFocFrames(rs, ls, fl, includeCfg: true))
        {
            _transport.SendCommand(f);
        }
        _presetsPushedFoc = true;
    }

    private void OnConnectedChanged(ConnectionStateEvent ev)
    {
        IsConnected = ev.Connected;
        IsMockConnected = ev.Connected && _transport.IsMock;
        ConnectButtonText = ev.Connected ? "Ngắt" : "Kết nối";
        _presetsPushedFoc = false;
        _presetsPushedStep6 = false;

        if (ev.Connected)
        {
            SafetyStatusText = "Sẵn sàng";
            SafetyStatusTone = StatusTone.Info;
            CanClearFault = false;
            SetFeedback($"Đã kết nối {ev.PortId} - Nhấn Auto Calib để nhận dạng", StatusTone.Info);
        }
        else
        {
            SafetyStatusText = "Chờ kết nối";
            SafetyStatusTone = StatusTone.Neutral;
            CanClearFault = false;
            ResetKpiAndCalibUi();
            SetFeedback("Đã ngắt kết nối ESC", StatusTone.Neutral);
        }
    }

    private void ResetKpiAndCalibUi()
    {
        KpiSpeedValue = "0 RPM";
        KpiSpeedSub = "Đặt: -- | eRPM: 0";
        KpiBusValue = "--.- V";
        KpiBusSub = "P: 0.0 W | VDDA: -- V";
        KpiCurrentValue = "0.00 A";
        KpiCurrentSub = "Iq: +0.00 A | Id: +0.00 A";
        KpiStateText = "CHƯA KẾT NỐI";
        KpiStateTone = StatusTone.Neutral;
        KpiStateSub = "Thuật toán: Chờ kết nối";

        IsCalibRunning = false;
        CalibStepProgress = 0;
        CalibStatusText = "Chưa Calib";
        CalibStatusTone = StatusTone.Neutral;
        CalibStageText = "Kết nối ESC rồi nhấn Auto Calib (0A, Rs, Ls, Flux).";
        RsText = "Rs: -- mOhm";
        LsText = "Ls: -- uH";
        FluxText = "Flux: -- uWb";
        EncoderText = "MT6701: --";
        CalibCompactSummary = "Rs: -- mOhm | Ls: -- uH | Flux: -- uWb";
    }

    private void OnTelemetry(TelemetryFrame tel)
    {
        _lastTelemetry = tel;
        double vbusV = tel.VBusMv / 1000.0;
        double itotA = tel.ITotalMa / 1000.0;
        double powerW = vbusV * itotA;

        // TopBar safety badge
        if (tel.Mode == EscMode.Fault || tel.FaultMask != 0)
        {
            string faults = EscProtocol.DecodeFaults(tel.FaultMask);
            SafetyStatusText = $"FAULT: {faults}";
            SafetyStatusTone = StatusTone.Danger;
            CanClearFault = true;
        }
        else
        {
            CanClearFault = false;
            (SafetyStatusText, SafetyStatusTone) = tel.Mode switch
            {
                EscMode.Idle => ("IDLE (An toàn)", StatusTone.Success),
                EscMode.Sensorless => ("6-Step BEMF", StatusTone.Info),
                EscMode.Foc => ("FOC SVPWM", StatusTone.Info),
                _ => ($"Mode ({(int)tel.Mode})", StatusTone.Warning),
            };
        }

        // KPI Row
        KpiBusValue = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V");
        KpiBusSub = string.Create(CultureInfo.InvariantCulture, $"P: {powerW:0.0} W | VDDA: {tel.VddaMv / 1000.0:0.00} V");
        KpiCurrentValue = string.Create(CultureInfo.InvariantCulture, $"{itotA:0.00} A");

        if (tel.Mode == EscMode.Fault)
        {
            KpiStateText = "FAULT LATCHED";
            KpiStateTone = StatusTone.Danger;
            KpiStateSub = "Đã ngắt công suất an toàn";
        }
        else if (tel.Mode == EscMode.Idle)
        {
            KpiStateText = "IDLE (AN TOÀN)";
            KpiStateTone = StatusTone.Success;
            KpiStateSub = "Động cơ đang dừng";
            KpiSpeedValue = "0 RPM";
        }

        UpdateTableRows(tel, vbusV, itotA, powerW);

        if (!IsPlotsPaused)
        {
            PushTelemetryPlotSample(tel, itotA, vbusV);
        }
    }

    private void OnSensorless(SensorlessFrame sl)
    {
        _lastSensorless = sl;
        if (IsFocSelected && sl.State == SlState.Idle)
        {
            return;
        }
        KpiSpeedValue = string.Create(CultureInfo.InvariantCulture, $"{sl.Rpm:N0} RPM");
        string tgt = sl.PiMode
            ? string.Create(CultureInfo.InvariantCulture, $"{sl.TargetRpm:N0} RPM")
            : string.Create(CultureInfo.InvariantCulture, $"Duty {sl.DutyPm / 10.0:0.0}%");
        KpiSpeedSub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {tgt} | eRPM: {sl.Erpm:N0}");
        KpiCurrentSub = string.Create(CultureInfo.InvariantCulture, $"Duty: {sl.DutyPm / 10.0:0.0}% | Step: {sl.TStepUs} us");

        if (sl.State != SlState.Idle)
        {
            string stateName = sl.State switch
            {
                SlState.Align => "Định vị rotor",
                SlState.Ramp => "Tăng tốc I-F",
                SlState.Closed => "Khóa BEMF",
                _ => sl.State.ToString(),
            };
            KpiStateText = $"6-STEP: {stateName}";
            KpiStateTone = sl.State == SlState.Closed ? StatusTone.Success : StatusTone.Warning;
            KpiStateSub = $"ZCD Lock: {sl.ZcdLocks} | Miss: {sl.ZcdMisses}";
        }
    }

    private void OnFoc(FocFrame foc)
    {
        _lastFoc = foc;
        if (!IsFocSelected && foc.State == FocState.Idle)
        {
            return;
        }
        KpiCurrentSub = string.Create(
            CultureInfo.InvariantCulture,
            $"Iq: {foc.IqMa / 1000.0:+0.00;-0.00;0.00} A | Id: {foc.IdMa / 1000.0:+0.00;-0.00;0.00} A");

        if (foc.State != FocState.Idle)
        {
            KpiSpeedValue = string.Create(CultureInfo.InvariantCulture, $"{foc.Rpm:N0} RPM");
            string tgt = foc.State == FocState.ClosedRpm && _targetRpmFoc is int t
                ? string.Create(CultureInfo.InvariantCulture, $"{t:N0} RPM")
                : "--";
            KpiSpeedSub = string.Create(CultureInfo.InvariantCulture, $"Đặt: {tgt} | Theta: {foc.ThetaDeg:0.0} deg");

            string stLabel = foc.State switch
            {
                FocState.OpenVq => "Quay hở SVPWM",
                FocState.Align => "Định vị trục d",
                FocState.IfRamp => "Tăng tốc I-F",
                FocState.ClosedIq => "Vòng kín Mô-men",
                FocState.ClosedRpm => "Vòng kín Tốc độ",
                FocState.IdentRs => "Đang đo Rs/Ls",
                FocState.IdentFlux => "Đang đo Từ thông",
                _ => foc.State.ToString(),
            };
            bool closed = foc.State is FocState.ClosedIq or FocState.ClosedRpm;
            KpiStateText = $"FOC: {stLabel}";
            KpiStateTone = closed ? StatusTone.Success : StatusTone.Warning;
            string sensorLabel = OptimizedPresets.FocObserverChoices
                .FirstOrDefault(c => c.Mode == foc.SensorMode)?.Label ?? foc.SensorMode.ToString();
            KpiStateSub = $"Cảm biến: {sensorLabel}";
        }
    }

    private void UpdateTableRows(TelemetryFrame tel, double vbusV, double itotA, double powerW)
    {
        TelemetryRows[1].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V / {powerW:0.0} W");
        TelemetryRows[2].MeasuredValue = string.Create(
            CultureInfo.InvariantCulture,
            $"{itotA:0.00} A ({tel.IuMa / 1000.0:+0.0;-0.0;0.0}/{tel.IvMa / 1000.0:+0.0;-0.0;0.0}/{tel.IwMa / 1000.0:+0.0;-0.0;0.0})");

        if (IsStep6Selected && _lastSensorless is { } sl && (tel.Mode == EscMode.Sensorless || sl.Rpm > 0))
        {
            string tgt = sl.PiMode
                ? string.Create(CultureInfo.InvariantCulture, $"{sl.TargetRpm:N0}")
                : string.Create(CultureInfo.InvariantCulture, $"Duty {sl.DutyPm / 10.0:0.0}%");
            TelemetryRows[0].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{sl.Rpm:N0} / {tgt} RPM");
            TelemetryRows[3].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"Duty: {sl.DutyPm / 10.0:0.0}% | Step: {sl.TStepUs} us");
            TelemetryRows[4].MeasuredValue = $"ZCD Lock: {sl.ZcdLocks} | Miss: {sl.ZcdMisses}";
        }
        else if (_lastFoc is { } foc && (tel.Mode == EscMode.Foc || IsFocSelected))
        {
            string tgt = _targetRpmFoc is int t ? string.Create(CultureInfo.InvariantCulture, $"{t:N0}") : "--";
            TelemetryRows[0].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"{foc.Rpm:N0} / {tgt} RPM");
            TelemetryRows[3].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"Id:{foc.IdMa / 1000.0:+0.00;-0.00;0.00} Iq:{foc.IqMa / 1000.0:+0.00;-0.00;0.00} A");
            TelemetryRows[4].MeasuredValue = string.Create(CultureInfo.InvariantCulture, $"Vd:{foc.VdMv / 1000.0:+0.00;-0.00;0.00} Vq:{foc.VqMv / 1000.0:+0.00;-0.00;0.00} V");
        }
        else
        {
            TelemetryRows[0].MeasuredValue = "0 / -- RPM";
            TelemetryRows[3].MeasuredValue = "--";
            TelemetryRows[4].MeasuredValue = "--";
        }

        string faultTxt = EscProtocol.DecodeFaults(tel.FaultMask);
        TelemetryRows[4].CalibValue = tel.FaultMask == 0 ? $"{_encSummary} - 0 lỗi" : $"FAULT: {faultTxt}";
    }

    private void PushTelemetryPlotSample(TelemetryFrame tel, double itotA, double vbusV)
    {
        double tS = tel.TMs / 1000.0;
        if (_tBuf.Count > 0 && tS < _tBuf.Last())
        {
            _tBuf.Clear();
            _rpmBuf.Clear();
            _targetRpmBuf.Clear();
            _itotBuf.Clear();
            _vbusBuf.Clear();
            _tEffBuf.Clear();
            _effBuf.Clear();
            _effRefBuf.Clear();
        }

        double rpm = 0.0;
        double tgtRpm = 0.0;
        double eff = 0.0;
        double effRef = 0.0;
        if (IsStep6Selected && _lastSensorless is { } sl)
        {
            rpm = sl.Rpm;
            tgtRpm = sl.PiMode ? sl.TargetRpm : 0.0;
            eff = sl.DutyPm / 10.0;
            EffortBadge = string.Create(CultureInfo.InvariantCulture, $"{eff:0.0} %");
        }
        else if (_lastFoc is { } foc)
        {
            rpm = foc.Rpm;
            tgtRpm = _targetRpmFoc ?? 0;
            eff = foc.IqMa / 1000.0;
            effRef = foc.IqRefMa / 1000.0;
            EffortBadge = string.Create(CultureInfo.InvariantCulture, $"{eff:+0.00;-0.00;0.00} A");
        }

        SpeedBadge = string.Create(CultureInfo.InvariantCulture, $"{(int)Math.Round(rpm):N0} RPM");
        ItotBadge = string.Create(CultureInfo.InvariantCulture, $"{itotA:0.00} A");
        VbusBadge = string.Create(CultureInfo.InvariantCulture, $"{vbusV:0.00} V");

        EnqueueBounded(_tBuf, tS);
        EnqueueBounded(_rpmBuf, rpm);
        EnqueueBounded(_targetRpmBuf, tgtRpm);
        EnqueueBounded(_itotBuf, itotA);
        EnqueueBounded(_vbusBuf, vbusV);
        EnqueueBounded(_tEffBuf, tS);
        EnqueueBounded(_effBuf, eff);
        EnqueueBounded(_effRefBuf, effRef);

        PublishLivePlots();
    }

    private void PublishLivePlots()
    {
        double[] tArr = [.. _tBuf];
        double[] rpmArr = [.. _rpmBuf];
        double[] tgtArr = [.. _targetRpmBuf];
        double[] itotArr = [.. _itotBuf];
        double[] vbusArr = [.. _vbusBuf];
        double[] tEffArr = [.. _tEffBuf];
        double[] effArr = [.. _effBuf];
        double[] effRefArr = [.. _effRefBuf];

        SpeedPlot = new PlotSeriesData(tArr, rpmArr, tgtArr, 500.0, true, SpeedColor, TargetColor, "RPM thực", "RPM đặt", "Thời gian (s)", "RPM");
        ItotPlot = new PlotSeriesData(tArr, itotArr, null, 0.6, true, ItotColor, null, "I_Total", null, "Thời gian (s)", "Ampe (A)");
        VbusPlot = new PlotSeriesData(tArr, vbusArr, null, 0.6, false, VbusColor, null, "V_bus", null, "Thời gian (s)", "Volt (V)");
        EffortPlot = IsFocSelected
            ? new PlotSeriesData(tEffArr, effArr, effRefArr, 0.8, false, IqColor, IqRefColor, "Iq thực", "Iq đặt", "Thời gian (s)", "Ampe (A)")
            : new PlotSeriesData(tEffArr, effArr, null, 10.0, true, DutyColor, null, "Duty (%)", null, "Thời gian (s)", "Duty (%)");
    }

    private void OnCalibStage(CalibStageEvent ev)
    {
        CalibStepProgress = ev.StepIndex;
        CalibStageText = ev.Message;
        if (ev.StepIndex < ev.TotalSteps)
        {
            CalibStatusText = $"Bước {ev.StepIndex}/{ev.TotalSteps}";
            CalibStatusTone = StatusTone.Warning;
        }
        SetFeedback(ev.Message, StatusTone.Info);
    }

    private void OnCalibCompleted(CalibResult res)
    {
        IsCalibRunning = false;
        _presetsPushedFoc = true;
        _presetsPushedStep6 = true;
        CalibStepProgress = AutoCalibCoordinator.TotalSteps;
        CalibStatusText = "Đã hiệu chuẩn";
        CalibStatusTone = StatusTone.Success;

        string src = res.FocIdentSupported ? "Đo thực tế" : "Mặc định 6-Step";
        CalibStageText = $"Hoàn tất ({src}) - Sẵn sàng chạy 6-Step & FOC.";
        RsText = $"Rs: {res.RsMohm} mOhm";
        LsText = $"Ls: {res.LsUh} uH";
        FluxText = $"Flux: {res.FluxUwb} uWb";
        EncoderText = res.EncPresent
            ? (res.EncCalibrated ? "MT6701: Sẵn sàng" : "MT6701: Có")
            : "0A: Đã Calib";
        CalibCompactSummary = $"Rs: {res.RsMohm} mOhm | Ls: {res.LsUh} uH | Flux: {res.FluxUwb} uWb";

        string tag = res.FocIdentSupported ? "Đo thực" : "Tối ưu 6-Step";
        TelemetryRows[0].CalibValue = $"{res.RsMohm} mOhm ({tag})";
        TelemetryRows[1].CalibValue = $"{res.LsUh} uH ({tag})";
        TelemetryRows[2].CalibValue = $"{res.FluxUwb} uWb ({tag})";
        TelemetryRows[3].CalibValue = $"{res.ZeroU}/{res.ZeroV}/{res.ZeroW}/{res.ZeroTot} mV";
        _encSummary = res.EncPresent ? "MT6701 OK" : "Sensorless";
        TelemetryRows[4].CalibValue = $"{_encSummary} - 0 lỗi";

        SetFeedback("Auto Calib hoàn tất - Sẵn sàng chạy 6-Step & FOC", StatusTone.Success);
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

    private void OnScopeSample(ScopeSample samp)
    {
        if (samp.Idx == 0 && _repairRounds == 0 && _scopeByIdx.Count >= _expectedScopeCount)
        {
            _scopeByIdx.Clear();
        }
        _scopeByIdx[samp.Idx] = samp;

        if (_repairRounds > 0 && _scopeByIdx.Count >= _expectedScopeCount)
        {
            StopRepairTimer();
            RenderScopeData();
        }
    }

    private void RenderScopeData()
    {
        StopRepairTimer();
        if (_scopeByIdx.Count == 0)
        {
            ScopeStatusText = "Trống";
            ScopeStatusTone = StatusTone.Neutral;
            return;
        }

        ScopeSample[] ordered = _scopeByIdx.Values.ToArray();
        double dtMs = 1000.0 / Math.Max(1.0, _scopeFsHz);
        double[] tMs = new double[ordered.Length];
        double[] iu = new double[ordered.Length];
        double[] iv = new double[ordered.Length];
        double[] iw = new double[ordered.Length];
        double iuPeak = 0.0, ivPeak = 0.0, iwPeak = 0.0;

        for (int i = 0; i < ordered.Length; i++)
        {
            tMs[i] = ordered[i].Idx * dtMs;
            iu[i] = ordered[i].IuMa * 0.001;
            iv[i] = ordered[i].IvMa * 0.001;
            iw[i] = ordered[i].IwMa * 0.001;
            iuPeak = Math.Max(iuPeak, Math.Abs(iu[i]));
            ivPeak = Math.Max(ivPeak, Math.Abs(iv[i]));
            iwPeak = Math.Max(iwPeak, Math.Abs(iw[i]));
        }

        IuPlot = new PlotSeriesData(tMs, iu, null, 0.8, false, PhaseUColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)");
        IvPlot = new PlotSeriesData(tMs, iv, null, 0.8, false, PhaseVColor, null, "Iv", null, "Thời gian (ms)", "Ampe (A)");
        IwPlot = new PlotSeriesData(tMs, iw, null, 0.8, false, PhaseWColor, null, "Iw", null, "Thời gian (ms)", "Ampe (A)");

        IuPeakBadge = string.Create(CultureInfo.InvariantCulture, $"Peak {iuPeak:0.00} A");
        IvPeakBadge = string.Create(CultureInfo.InvariantCulture, $"Peak {ivPeak:0.00} A");
        IwPeakBadge = string.Create(CultureInfo.InvariantCulture, $"Peak {iwPeak:0.00} A");

        ScopeFftResult fft = ScopeFftAnalyzer.ComputeHannFftThd(iu, _scopeFsHz);
        int count4k = 0;
        while (count4k < fft.FreqsKhz.Length && fft.FreqsKhz[count4k] <= 4.0)
        {
            count4k++;
        }
        double[] fx = fft.FreqsKhz[..Math.Max(1, count4k)];
        double[] fy = fft.MagA[..Math.Max(1, count4k)];

        FftPlot = new PlotSeriesData(fx, fy, null, 0.4, true, FftColor, null, "FFT", null, "Tần số (kHz)", "Biên độ (A)", FixedXMax: 4.0);
        FftThdBadge = string.Create(CultureInfo.InvariantCulture, $"THD {fft.ThdPct:0.0}%");
        ThdSummaryText = string.Create(
            CultureInfo.InvariantCulture,
            $"THD {fft.ThdPct:0.00}% | f1 {fft.F1Hz:0} Hz | H5/H7 {fft.H5Pct:0.0}/{fft.H7Pct:0.0}%");

        int avg = SelectedAvg.Avg;
        string avgTag = avg > 1 ? $" {avg}x" : "";
        bool full = ordered.Length >= _expectedScopeCount;
        ScopeStatusText = $"{ordered.Length}/{_expectedScopeCount}{avgTag}";
        ScopeStatusTone = full ? StatusTone.Success : StatusTone.Warning;
        _transport.SendCommand(EscProtocol.BuildFocPerf());
    }

    private void OnResponse(ProtocolResponse resp)
    {
        if (resp.Ok && resp.Tag == "CAP_STAT" && resp.Extra.Count >= 4)
        {
            if (int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int state) &&
                int.TryParse(resp.Extra[1], CultureInfo.InvariantCulture, out int count) &&
                int.TryParse(resp.Extra[3], CultureInfo.InvariantCulture, out int fsHz))
            {
                if (fsHz > 0)
                {
                    _scopeFsHz = fsHz;
                }
                if (state == 3)
                {
                    StopScopePolling();
                    ScopeStatusText = $"Tải {count} mẫu...";
                    ScopeStatusTone = StatusTone.Warning;
                    _scopeByIdx.Clear();
                    _transport.SendCommand(EscProtocol.BuildFocCapDump());
                }
                else if (state is 1 or 2)
                {
                    ScopeStatusText = $"Ghi {count}/512";
                    ScopeStatusTone = StatusTone.Warning;
                }
            }
        }
        else if (resp.Ok && resp.Tag == "CAP_DONE")
        {
            int expected = resp.Extra.Count > 0 && int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int c)
                ? c
                : EscProtocol.ScopeLen;
            OnScopeDumpDone(expected);
            SetFeedback("Đã chụp xong sóng 3 pha 16 kHz & FFT", StatusTone.Success);
        }
        else if (resp.Ok && resp.Tag == "FOC_PERF" && resp.Extra.Count >= 3)
        {
            if (int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int last01) &&
                int.TryParse(resp.Extra[1], CultureInfo.InvariantCulture, out int max01) &&
                int.TryParse(resp.Extra[2], CultureInfo.InvariantCulture, out int ovr))
            {
                IsrPerfText = string.Create(CultureInfo.InvariantCulture, $"ISR: {last01 / 10.0:0.0} us (OVR:{ovr})");
            }
        }
        else if (!resp.Ok && (resp.Tag.StartsWith("CAP_", StringComparison.Ordinal) || resp.Tag == "NO_SCOPE"))
        {
            StopScopePolling();
            ScopeStatusText = $"Lỗi: {resp.Tag}";
            ScopeStatusTone = StatusTone.Warning;
            SetFeedback($"Lỗi Scope 16 kHz: {resp.Tag}", StatusTone.Warning);
        }
        else if (!resp.Ok && resp.Tag is not ("PING" or "UNKNOWN"))
        {
            SetFeedback($"Phản hồi ESC: {resp.Tag}", StatusTone.Warning);
        }
    }

    private void StartScopePolling()
    {
        StopScopePolling();
        int ticks = 0;
        _scopePollSub = Observable.Interval(TimeSpan.FromMilliseconds(80), _timeProvider)
            .Subscribe(_ => RunOnUi(() =>
            {
                ticks++;
                if (ticks > 35)
                {
                    StopScopePolling();
                    ScopeStatusText = "Timeout";
                    ScopeStatusTone = StatusTone.Warning;
                    return;
                }
                _transport.SendCommand(EscProtocol.BuildFocCapStat());
            }));
    }

    private void StopScopePolling()
    {
        _scopePollSub?.Dispose();
        _scopePollSub = null;
    }

    private void ArmScopeRepairTimeout()
    {
        StopRepairTimer();
        _scopeRepairSub = Observable.Timer(TimeSpan.FromMilliseconds(200), _timeProvider)
            .Subscribe(_ => RunOnUi(RenderScopeData));
    }

    private void StopRepairTimer()
    {
        _scopeRepairSub?.Dispose();
        _scopeRepairSub = null;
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
        string xLabel, string yLabel, double minSpan, bool floorZero, double? fixedXMax = null)
        => new([], [], null, minSpan, floorZero, primary, refColor, pLabel, rLabel, xLabel, yLabel, fixedXMax);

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
        StopScopePolling();
        StopRepairTimer();
        _subscriptions.Dispose();
        _autoCalib.Dispose();
    }
}

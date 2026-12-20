using System.Collections.ObjectModel;
using System.Globalization;
using Avalonia.Media;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using R3;

namespace EscDemoStudio.ViewModels;

public sealed partial class TrajectoryViewModel : ObservableObject, IDisposable
{
    private const int MaxTrajectorySamples = 2400; // 12 s @ 200 Hz TRJ

    private static readonly Color PosColor = Color.Parse("#0047B3");
    private static readonly Color RefColor = Color.Parse("#64748B");
    private static readonly Color ErrColor = Color.Parse("#DC2626");
    private static readonly Color VelColor = Color.Parse("#0284C7");
    private static readonly Color IqColor = Color.Parse("#15803D");
    private static readonly Color Step6DutyColor = Color.Parse("#D97706");
    private static readonly Color CoggingColor = Color.Parse("#6D28D9");

    private readonly IEscTransport _transport;
    private readonly TimeProvider _timeProvider;
    private readonly Action<Action> _runOnUi;
    private readonly Action<string, StatusTone> _setFeedback;
    private readonly Func<bool> _isEncoderCalibrated;

    private readonly List<TrajectoryFrame> _samples = new(MaxTrajectorySamples);
    private readonly short[] _cogBins = new short[EscProtocol.CoggingBinCount];
    private readonly bool[] _cogChunkLoaded = new bool[EscProtocol.CoggingBinCount / 8];

    private IDisposable? _cogPollSub;
    private IDisposable? _cogReadTimeoutSub;
    private IDisposable? _plotThrottleSub;
    private bool _plotsDirty;
    private bool _readingCoggingLut;
    private int _nextCogChunkStart;
    private int _runT0Ms = -1;
    private string _activeRunLabel = string.Empty;
    private bool _activeRunIsStep6;

    public TrajectoryViewModel(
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

        ProfileChoices = new ObservableCollection<OptimizedPresets.TrajectoryProfileChoice>(OptimizedPresets.TrajectoryProfiles);
        _selectedProfile = ProfileChoices[0];
        ComparisonRows = [];

        _trajPosPlot = new PlotSeriesData([], [], null, 90.0, false, PosColor, RefColor, "Góc thực", "Góc đặt", "Thời gian (s)", "Độ (deg)");
        _trajErrPlot = new PlotSeriesData([], [], null, 2.0, false, ErrColor, null, "Sai số e_theta", null, "Thời gian (s)", "Độ (deg)");
        _trajVelPlot = new PlotSeriesData([], [], null, 60.0, false, VelColor, RefColor, "Vận tốc thực", "Vận tốc đặt", "Thời gian (s)", "RPM");
        _trajEffortPlot = new PlotSeriesData([], [], null, 0.8, false, IqColor, null, "Iq (A)", null, "Thời gian (s)", "Ampe (A)");
        _coggingMapPlot = new PlotSeriesData([], [], null, 200.0, false, CoggingColor, null, "Cogging LUT (mA)", null, "Góc cơ (deg)", "Dòng bù (mA)", FixedXMax: 360.0);

        // Coalesce 200 Hz TRJ updates to ~25 Hz plot redraws for smooth 60 FPS UI
        _plotThrottleSub = Observable.Interval(TimeSpan.FromMilliseconds(40), _timeProvider)
            .Subscribe(_ =>
            {
                if (_plotsDirty)
                {
                    _runOnUi(FlushPlots);
                }
            });
    }

    public ObservableCollection<OptimizedPresets.TrajectoryProfileChoice> ProfileChoices { get; }
    public ObservableCollection<BenchmarkComparisonRow> ComparisonRows { get; }

    public int SampleCount => _samples.Count;
    public bool IsReadingCoggingLut => _readingCoggingLut;
    public bool HasCoggingMapData => _cogChunkLoaded.All(x => x);

    // Trajectory controls
    [ObservableProperty] private bool _isFocTrajSelected = true;
    [ObservableProperty] private bool _isStep6TrajSelected;
    [ObservableProperty] private OptimizedPresets.TrajectoryProfileChoice _selectedProfile;
    [ObservableProperty] private decimal? _amplitudeDeg = 360m;
    [ObservableProperty] private decimal? _cruiseRpm = 180m;
    [ObservableProperty] private decimal? _sineFreqHz = 0.50m;
    [ObservableProperty] private int _feedforwardPct = 100;
    [ObservableProperty] private bool _isFf100 = true;
    [ObservableProperty] private bool _isFf0;

    // Anti-Cogging 256-bin state
    [ObservableProperty] private bool _isCoggingValid;
    [ObservableProperty] private bool _isCoggingEnabled;
    [ObservableProperty] private bool _isCoggingCalibrating;
    [ObservableProperty] private int _coggingProgressPct;
    [ObservableProperty] private string _coggingStatusText = "LUT: Chưa học";
    [ObservableProperty] private StatusTone _coggingStatusTone = StatusTone.Neutral;
    [ObservableProperty] private string _coggingToggleText = "Bù Cogging: TẮT";
    [ObservableProperty] private string _coggingHarmonicsText = "Chạy Học Cogging (8.75s) để tự học 256 bin 12N14P";

    // Bottom-right panel switcher (0=Effort, 1=Cogging Map, 2=A/B Compare)
    [ObservableProperty] private int _bottomRightMode;
    [ObservableProperty] private bool _isIqViewSelected = true;
    [ObservableProperty] private bool _isCogMapViewSelected;
    [ObservableProperty] private bool _isCompareViewSelected;

    // Plots & badges
    [ObservableProperty] private PlotSeriesData _trajPosPlot;
    [ObservableProperty] private PlotSeriesData _trajErrPlot;
    [ObservableProperty] private PlotSeriesData _trajVelPlot;
    [ObservableProperty] private PlotSeriesData _trajEffortPlot;
    [ObservableProperty] private PlotSeriesData _coggingMapPlot;

    [ObservableProperty] private string _trajPosBadge = "--";
    [ObservableProperty] private string _trajErrBadge = "RMS -- | Max --";
    [ObservableProperty] private string _trajVelBadge = "RMS -- RPM";
    [ObservableProperty] private string _trajEffortTitle = "Dòng mô-men Iq (200 Hz)";
    [ObservableProperty] private string _trajEffortBadge = "--";
    [ObservableProperty] private string _metricsSummaryText = "Chưa có dữ liệu quỹ đạo 200 Hz (TRJ)";

    public bool IsTrapezoidSelected => SelectedProfile.Type == TrajectoryType.Trapezoid;
    public bool IsSinusoidSelected => SelectedProfile.Type == TrajectoryType.Sinusoid;
    public bool IsFocFf0Active => IsFocTrajSelected && IsFf0;
    public bool IsFocFf100Active => IsFocTrajSelected && IsFf100;

    partial void OnSelectedProfileChanged(OptimizedPresets.TrajectoryProfileChoice value)
    {
        OnPropertyChanged(nameof(IsTrapezoidSelected));
        OnPropertyChanged(nameof(IsSinusoidSelected));
    }

    [RelayCommand]
    public void SelectTrajAlgo(string algo)
    {
        bool step6 = string.Equals(algo, "step6", StringComparison.Ordinal);
        IsStep6TrajSelected = step6;
        IsFocTrajSelected = !step6;
        TrajEffortTitle = step6 ? "Duty 6-Step (Pos P -> Speed PI)" : "Dòng mô-men Iq (200 Hz)";
        OnPropertyChanged(nameof(IsFocFf0Active));
        OnPropertyChanged(nameof(IsFocFf100Active));
    }

    [RelayCommand]
    public void SelectFf(string ffStr)
    {
        if (int.TryParse(ffStr, CultureInfo.InvariantCulture, out int pct))
        {
            FeedforwardPct = Math.Clamp(pct, 0, 100);
            IsFf100 = FeedforwardPct >= 50;
            IsFf0 = !IsFf100;
            OnPropertyChanged(nameof(IsFocFf0Active));
            OnPropertyChanged(nameof(IsFocFf100Active));
        }
    }

    [RelayCommand]
    public void SelectBottomRightMode(string modeStr)
    {
        if (int.TryParse(modeStr, CultureInfo.InvariantCulture, out int m))
        {
            BottomRightMode = Math.Clamp(m, 0, 2);
            IsIqViewSelected = BottomRightMode == 0;
            IsCogMapViewSelected = BottomRightMode == 1;
            IsCompareViewSelected = BottomRightMode == 2;
        }
    }

    [RelayCommand]
    public void RunTrajectory()
    {
        if (!_transport.IsConnected)
        {
            _setFeedback("Chưa kết nối ESC", StatusTone.Warning);
            return;
        }
        if (!_isEncoderCalibrated())
        {
            _setFeedback("Cần căn chỉnh MT6701 trước khi chạy quỹ đạo (Auto Calib hoặc Align MT6701)", StatusTone.Warning);
            return;
        }

        // Save previous run metrics into comparison table if meaningful
        CommitCurrentRunToComparison();

        _samples.Clear();
        _runT0Ms = -1;
        _plotsDirty = false;

        TrajectoryType type = SelectedProfile.Type;
        int ampDeg = Math.Clamp((int)Math.Round((double)(AmplitudeDeg ?? 360m)), -36000, 36000);
        int ampMdeg = ampDeg * 1000;
        int param = type switch
        {
            TrajectoryType.Trapezoid => Math.Clamp((int)Math.Round((double)(CruiseRpm ?? 180m)), 30, 6000),
            TrajectoryType.Sinusoid => Math.Clamp((int)Math.Round((double)(SineFreqHz ?? 0.50m) * 1000.0), 100, 3000),
            _ => 0,
        };
        _activeRunIsStep6 = IsStep6TrajSelected;
        int ff = _activeRunIsStep6 ? 0 : Math.Clamp(FeedforwardPct, 0, 100);
        string profTag = type switch
        {
            TrajectoryType.Trapezoid => $"Trap {param}RPM",
            TrajectoryType.Sinusoid => string.Create(CultureInfo.InvariantCulture, $"Sin {param / 1000.0:0.0}Hz"),
            _ => $"Step {ampDeg}deg",
        };
        if (_activeRunIsStep6)
        {
            // v3.9.1 Classic Voltage-Mode 6-Step: pure Pos P -> Speed PI -> Duty (no FF, no Anti-Cogging LUT)
            _activeRunLabel = $"6-Step {profTag} (PI->Duty)";
            TrajEffortTitle = "Duty 6-Step (Pos P -> Speed PI)";
        }
        else
        {
            string lutTag = IsCoggingEnabled ? "+LUT" : "";
            _activeRunLabel = $"FOC {profTag} FF={ff}%{lutTag}";
            TrajEffortTitle = "Dòng mô-men Iq (200 Hz)";
        }

        string frame = _activeRunIsStep6
            ? EscProtocol.BuildStep6Traj(type, ampMdeg, param, 0)
            : EscProtocol.BuildFocTraj(type, ampMdeg, param, ff);
        _transport.SendCommand(frame);
        _setFeedback($"Đang chạy quỹ đạo {_activeRunLabel} (stream 200 Hz TRJ)...", StatusTone.Info);
    }

    [RelayCommand]
    public void StartCoggingCalib()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        if (!_isEncoderCalibrated())
        {
            _setFeedback("Cần căn chỉnh MT6701 trước khi học Anti-Cogging", StatusTone.Warning);
            return;
        }
        IsCoggingCalibrating = true;
        CoggingProgressPct = 0;
        CoggingStatusText = "Học Cogging 0%";
        CoggingStatusTone = StatusTone.Warning;

        _transport.SendCommand(EscProtocol.BuildStop());
        _transport.SendCommand(EscProtocol.BuildFocCalCogging());
        StartCoggingPolling();
        _setFeedback("Đang tự học Anti-Cogging 2 chiều CW + CCW (+-15 RPM, ~8.75s)...", StatusTone.Info);
    }

    [RelayCommand]
    public void ToggleCoggingComp()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        if (!IsCoggingValid)
        {
            _setFeedback("Chưa học bảng Anti-Cogging 256 bin", StatusTone.Warning);
            return;
        }
        bool next = !IsCoggingEnabled;
        _transport.SendCommand(EscProtocol.BuildFocCogEn(next));
        _transport.SendCommand(EscProtocol.BuildFocCogInfo());
    }

    [RelayCommand]
    public void ReadCoggingMap()
    {
        if (!_transport.IsConnected)
        {
            return;
        }
        if (!IsCoggingValid)
        {
            _setFeedback("Chưa có dữ liệu Anti-Cogging để đọc - hãy nhấn Học Cogging trước", StatusTone.Warning);
            return;
        }
        StartCoggingLutRead();
    }

    [RelayCommand]
    public void ClearComparison()
    {
        ComparisonRows.Clear();
    }

    public void OnTrajectoryFrame(TrajectoryFrame frame, bool paused)
    {
        if (_runT0Ms < 0 || frame.TMs < _runT0Ms)
        {
            _runT0Ms = frame.TMs;
        }
        if (_samples.Count >= MaxTrajectorySamples)
        {
            _samples.RemoveAt(0);
        }
        _samples.Add(frame);
        if (!paused)
        {
            _plotsDirty = true;
        }
    }

    public void OnFocFrame(FocFrame foc)
    {
        if (IsCoggingCalibrating && foc.State == FocState.Idle)
        {
            _transport.SendCommand(EscProtocol.BuildFocCogInfo());
        }
    }

    public void OnCogInfo(CogInfoSnapshot cog)
    {
        IsCoggingValid = cog.Valid;
        IsCoggingEnabled = cog.Enabled;
        CoggingProgressPct = cog.ProgressPct;
        CoggingToggleText = cog.Enabled ? "Bù Cogging: BẬT" : "Bù Cogging: TẮT";

        if (cog.Valid)
        {
            bool wasCalibrating = IsCoggingCalibrating;
            IsCoggingCalibrating = false;
            StopCoggingPolling();
            CoggingStatusText = $"LUT: Peak {cog.PeakMa} / RMS {cog.RmsMa} mA";
            CoggingStatusTone = cog.Enabled ? StatusTone.Success : StatusTone.Info;
            if (wasCalibrating)
            {
                _setFeedback($"Hoàn tất học Anti-Cogging 256 bin (Peak {cog.PeakMa} mA, RMS {cog.RmsMa} mA)", StatusTone.Success);
                StartCoggingLutRead();
            }
        }
        else if (IsCoggingCalibrating)
        {
            CoggingStatusText = $"Học Cogging {cog.ProgressPct}%";
            CoggingStatusTone = StatusTone.Warning;
        }
        else
        {
            CoggingStatusText = "LUT: Chưa học";
            CoggingStatusTone = StatusTone.Neutral;
        }
    }

    public void OnCogBin(int startBin, short[] values)
    {
        if (startBin < 0 || startBin + values.Length > EscProtocol.CoggingBinCount)
        {
            return;
        }
        Array.Copy(values, 0, _cogBins, startBin, values.Length);
        int chunkIdx = startBin / 8;
        if (chunkIdx >= 0 && chunkIdx < _cogChunkLoaded.Length)
        {
            _cogChunkLoaded[chunkIdx] = true;
        }

        if (!_readingCoggingLut)
        {
            return;
        }

        _nextCogChunkStart = startBin + 8;
        if (_nextCogChunkStart < EscProtocol.CoggingBinCount)
        {
            ArmCogReadTimeout();
            _transport.SendCommand(EscProtocol.BuildFocCogGet(_nextCogChunkStart));
        }
        else
        {
            FinishCoggingLutRead();
        }
    }

    public void CommitCurrentRunToComparison()
    {
        if (_samples.Count < 10 || string.IsNullOrEmpty(_activeRunLabel))
        {
            return;
        }
        TrajectorySummary sum = TrajectoryMetrics.ComputeTrackingSummary(_samples);
        string rmsPos = string.Create(CultureInfo.InvariantCulture, $"{sum.RmsPosErrorDeg:0.00} deg");
        string maxPos = string.Create(CultureInfo.InvariantCulture, $"{sum.MaxPosErrorDeg:0.00} deg");
        string rmsVel = string.Create(CultureInfo.InvariantCulture, $"{sum.RmsVelErrorRpm:0.0} RPM");
        string note = _activeRunIsStep6
            ? $"{sum.SectorTransitions} bước chuyển mạch"
            : string.Create(CultureInfo.InvariantCulture, $"Iq đỉnh {sum.PeakIqA:0.00} A");

        // Replace existing row with same label or prepend newest (keep top 6 for zero-scroll card)
        for (int i = 0; i < ComparisonRows.Count; i++)
        {
            if (ComparisonRows[i].Scenario == _activeRunLabel)
            {
                ComparisonRows.RemoveAt(i);
                break;
            }
        }
        ComparisonRows.Insert(0, new BenchmarkComparisonRow(_activeRunLabel, rmsPos, maxPos, rmsVel, note));
        while (ComparisonRows.Count > 6)
        {
            ComparisonRows.RemoveAt(ComparisonRows.Count - 1);
        }
        _activeRunLabel = string.Empty;
    }

    public void FlushPlots()
    {
        _plotsDirty = false;
        int n = _samples.Count;
        if (n == 0)
        {
            TrajPosPlot = new PlotSeriesData([], [], null, 90.0, false, PosColor, RefColor, "Góc thực", "Góc đặt", "Thời gian (s)", "Độ (deg)");
            TrajErrPlot = new PlotSeriesData([], [], null, 2.0, false, ErrColor, null, "Sai số e_theta", null, "Thời gian (s)", "Độ (deg)");
            TrajVelPlot = new PlotSeriesData([], [], null, 60.0, false, VelColor, RefColor, "Vận tốc thực", "Vận tốc đặt", "Thời gian (s)", "RPM");
            TrajEffortPlot = new PlotSeriesData([], [], null, 0.8, false, IqColor, null, "Iq (A)", null, "Thời gian (s)", "Ampe (A)");
            return;
        }

        double[] tS = new double[n];
        double[] pos = new double[n];
        double[] posRef = new double[n];
        double[] err = new double[n];
        double[] vel = new double[n];
        double[] velRef = new double[n];
        double[] effort = new double[n];

        int t0 = _runT0Ms >= 0 ? _runT0Ms : _samples[0].TMs;
        for (int i = 0; i < n; i++)
        {
            TrajectoryFrame f = _samples[i];
            tS[i] = (f.TMs - t0) * 0.001;
            pos[i] = f.PosDeg;
            posRef[i] = f.PosRefDeg;
            err[i] = f.PosErrorDeg;
            vel[i] = f.VelRpm;
            velRef[i] = f.VelRefRpm;
            effort[i] = _activeRunIsStep6 ? f.DutyPct : (f.IqMa * 0.001);
        }

        TrajectorySummary sum = TrajectoryMetrics.ComputeTrackingSummary(_samples);
        TrajectoryFrame last = _samples[^1];

        TrajPosBadge = string.Create(CultureInfo.InvariantCulture, $"{last.PosDeg:0.0} deg");
        TrajErrBadge = string.Create(CultureInfo.InvariantCulture, $"RMS {sum.RmsPosErrorDeg:0.00} | Max {sum.MaxPosErrorDeg:0.00} deg");
        TrajVelBadge = string.Create(CultureInfo.InvariantCulture, $"RMS {sum.RmsVelErrorRpm:0.0} RPM");
        TrajEffortBadge = _activeRunIsStep6
            ? string.Create(CultureInfo.InvariantCulture, $"Sec {last.Sector} ({last.BridgeLabel}) - {last.DutyPct:0.0}%")
            : string.Create(CultureInfo.InvariantCulture, $"Iq {last.IqMa * 0.001:+0.00;-0.00;0.00} A");

        MetricsSummaryText = _activeRunIsStep6
            ? string.Create(CultureInfo.InvariantCulture, $"6-Step ({n} mẫu): e_th RMS {sum.RmsPosErrorDeg:0.00} deg (Max {sum.MaxPosErrorDeg:0.00}) | {sum.SectorTransitions} chuyển mạch")
            : string.Create(CultureInfo.InvariantCulture, $"FOC TRJ ({n} mẫu): e_theta RMS {sum.RmsPosErrorDeg:0.00} deg (Max {sum.MaxPosErrorDeg:0.00}) | e_w RMS {sum.RmsVelErrorRpm:0.0} RPM");

        TrajPosPlot = new PlotSeriesData(tS, pos, posRef, 45.0, false, PosColor, RefColor, "Góc thực", "Góc đặt", "Thời gian (s)", "Độ (deg)");
        TrajErrPlot = new PlotSeriesData(tS, err, null, 2.0, false, ErrColor, null, "Sai số e_theta", null, "Thời gian (s)", "Độ (deg)");
        TrajVelPlot = new PlotSeriesData(tS, vel, velRef, 50.0, false, VelColor, RefColor, "Vận tốc thực", "Vận tốc đặt", "Thời gian (s)", "RPM");
        TrajEffortPlot = _activeRunIsStep6
            ? new PlotSeriesData(tS, effort, null, 15.0, true, Step6DutyColor, null, "Duty 6-Step (%)", null, "Thời gian (s)", "Duty (%)")
            : new PlotSeriesData(tS, effort, null, 0.8, false, IqColor, null, "Iq (A)", null, "Thời gian (s)", "Ampe (A)");
    }

    public void ClearPlots()
    {
        _samples.Clear();
        _runT0Ms = -1;
        _plotsDirty = false;
        TrajPosBadge = "--";
        TrajErrBadge = "RMS -- | Max --";
        TrajVelBadge = "RMS -- RPM";
        TrajEffortBadge = "--";
        MetricsSummaryText = "Đã xóa dữ liệu quỹ đạo";
        FlushPlots();
    }

    public void StopBackgroundWork()
    {
        StopCoggingPolling();
        StopCogReadTimeout();
        IsCoggingCalibrating = false;
        _readingCoggingLut = false;
        CommitCurrentRunToComparison();
    }

    public void ResetOnDisconnect()
    {
        StopBackgroundWork();
        IsCoggingValid = false;
        IsCoggingEnabled = false;
        CoggingProgressPct = 0;
        CoggingStatusText = "LUT: Chưa học";
        CoggingStatusTone = StatusTone.Neutral;
        CoggingToggleText = "Bù Cogging: TẮT";
        CoggingHarmonicsText = "Chạy Học Cogging (8.75s) để tự học 256 bin 12N14P";
    }

    private void StartCoggingPolling()
    {
        StopCoggingPolling();
        _cogPollSub = Observable.Interval(TimeSpan.FromMilliseconds(250), _timeProvider)
            .Subscribe(_ => _runOnUi(() =>
            {
                if (IsCoggingCalibrating && _transport.IsConnected)
                {
                    _transport.SendCommand(EscProtocol.BuildFocCogInfo());
                }
            }));
    }

    private void StopCoggingPolling()
    {
        _cogPollSub?.Dispose();
        _cogPollSub = null;
    }

    private void StartCoggingLutRead()
    {
        Array.Clear(_cogChunkLoaded);
        _readingCoggingLut = true;
        _nextCogChunkStart = 0;
        ArmCogReadTimeout();
        // Send strictly 1 chunk at a time so STM32 g_cmd_q (depth 20) never overflows!
        _transport.SendCommand(EscProtocol.BuildFocCogGet(0));
    }

    private void FinishCoggingLutRead()
    {
        _readingCoggingLut = false;
        StopCogReadTimeout();

        double[] deg = new double[EscProtocol.CoggingBinCount];
        double[] ma = new double[EscProtocol.CoggingBinCount];
        for (int i = 0; i < EscProtocol.CoggingBinCount; i++)
        {
            deg[i] = i * (360.0 / EscProtocol.CoggingBinCount);
            ma[i] = _cogBins[i];
        }
        CoggingMapPlot = new PlotSeriesData(deg, ma, null, 160.0, false, CoggingColor, null, "Bù Cogging (mA)", null, "Góc cơ (deg)", "Dòng bù (mA)", FixedXMax: 360.0);

        CoggingHarmonicResult harm = TrajectoryMetrics.ComputeCoggingHarmonics(_cogBins);
        CoggingHarmonicsText = string.Create(
            CultureInfo.InvariantCulture,
            $"Hài trội: bậc {harm.DominantOrder} ({harm.DominantAmpMa:0} mA) | B14: {harm.Order14Ma:0} | B12: {harm.Order12Ma:0} | B36: {harm.Order36Ma:0} mA");
        SelectBottomRightMode("1");
    }

    private void ArmCogReadTimeout()
    {
        StopCogReadTimeout();
        _cogReadTimeoutSub = Observable.Timer(TimeSpan.FromMilliseconds(1200), _timeProvider)
            .Subscribe(_ => _runOnUi(() =>
            {
                if (_readingCoggingLut)
                {
                    _readingCoggingLut = false;
                    _setFeedback("Hết thời gian đọc bảng Anti-Cogging 256 bin", StatusTone.Warning);
                }
            }));
    }

    private void StopCogReadTimeout()
    {
        _cogReadTimeoutSub?.Dispose();
        _cogReadTimeoutSub = null;
    }

    public void Dispose()
    {
        StopCoggingPolling();
        StopCogReadTimeout();
        _plotThrottleSub?.Dispose();
    }
}

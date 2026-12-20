using System.Collections.ObjectModel;
using System.Globalization;
using Avalonia.Media;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using R3;

namespace EscDemoStudio.ViewModels;

public sealed partial class ScopeViewModel : ObservableObject, IDisposable
{
    private static readonly Color PhaseUColor = Color.Parse("#2563EB");
    private static readonly Color PhaseVColor = Color.Parse("#15803D");
    private static readonly Color PhaseWColor = Color.Parse("#D97706");
    private static readonly Color FftColor = Color.Parse("#0047B3");
    private static readonly Color IdRefColor = Color.Parse("#64748B");
    private static readonly Color VdColor = Color.Parse("#6D28D9");

    private readonly IEscTransport _transport;
    private readonly TimeProvider _timeProvider;
    private readonly Action<Action> _runOnUi;
    private readonly Action<string, StatusTone> _setFeedback;

    private readonly SortedDictionary<int, ScopeSample> _scopeByIdx = new();
    private IDisposable? _scopePollSub;
    private IDisposable? _scopeRepairSub;
    private int _expectedScopeCount = EscProtocol.ScopeLen;
    private int _repairRounds;
    private double _scopeFsHz = 16000.0;
    private bool _activeCaptureIsIdStep;
    private bool _stopAfterIdStepCapture;

    public ScopeViewModel(
        IEscTransport transport,
        TimeProvider timeProvider,
        Action<Action> runOnUi,
        Action<string, StatusTone> setFeedback)
    {
        _transport = transport;
        _timeProvider = timeProvider;
        _runOnUi = runOnUi;
        _setFeedback = setFeedback;

        DecimChoices =
        [
            new("16 kHz", 1),
            new("8 kHz", 2),
            new("4 kHz", 4),
            new("2 kHz", 8),
            new("1 kHz", 16),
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

        _plot1 = MakeEmpty(PhaseUColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _plot2 = MakeEmpty(PhaseVColor, null, "Iv", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _plot3 = MakeEmpty(PhaseWColor, null, "Iw", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        _plot4 = MakeEmpty(FftColor, null, "FFT Iu", null, "Tần số (kHz)", "Biên độ (A)", 0.4, true, 4.0);
    }

    public ObservableCollection<ScopeDecimChoice> DecimChoices { get; }
    public ObservableCollection<ScopeTrigChoice> TrigChoices { get; }
    public ObservableCollection<ScopeAvgChoice> AvgChoices { get; }

    public int SampleCount => _scopeByIdx.Count;
    public bool IsBusy => _scopePollSub is not null || _scopeRepairSub is not null;

    [ObservableProperty] private bool _isThreePhaseMode = true;
    [ObservableProperty] private bool _isIdStepMode;

    [ObservableProperty] private ScopeDecimChoice _selectedDecim;
    [ObservableProperty] private ScopeTrigChoice _selectedTrig;
    [ObservableProperty] private ScopeAvgChoice _selectedAvg;
    [ObservableProperty] private decimal? _idStepAmpMa = 1500m;
    [ObservableProperty] private decimal? _idStepFreqHz = 100m;

    [ObservableProperty] private string _scopeStatusText = "IDLE";
    [ObservableProperty] private StatusTone _scopeStatusTone = StatusTone.Neutral;
    [ObservableProperty] private string _isrPerfText = "ISR: -- us";
    [ObservableProperty] private string _summaryMetricsText = "THD: --% | f1: -- Hz | H5/H7: --/--";

    [ObservableProperty] private string _plot1Title = "Dòng pha U - Iu (A)";
    [ObservableProperty] private string _plot2Title = "Dòng pha V - Iv (A)";
    [ObservableProperty] private string _plot3Title = "Dòng pha W - Iw (A)";
    [ObservableProperty] private string _plot4Title = "Phổ FFT dòng pha Iu (0 - 4 kHz)";

    [ObservableProperty] private string _plot1Badge = "--";
    [ObservableProperty] private string _plot2Badge = "--";
    [ObservableProperty] private string _plot3Badge = "--";
    [ObservableProperty] private string _plot4Badge = "--";

    [ObservableProperty] private PlotSeriesData _plot1;
    [ObservableProperty] private PlotSeriesData _plot2;
    [ObservableProperty] private PlotSeriesData _plot3;
    [ObservableProperty] private PlotSeriesData _plot4;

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

    [RelayCommand]
    public void SelectScopeMode(string mode)
    {
        bool idStep = string.Equals(mode, "idstep", StringComparison.Ordinal);
        IsIdStepMode = idStep;
        IsThreePhaseMode = !idStep;
        ApplyPlotTitles(idStep);
    }

    [RelayCommand]
    public void CaptureScope()
    {
        if (!_transport.IsConnected)
        {
            _setFeedback("Chưa kết nối ESC", StatusTone.Warning);
            return;
        }
        int decim = SelectedDecim.Decim;
        ScopeTrigger trig = SelectedTrig.Trig;
        int avg = SelectedAvg.Avg;
        if (avg > 1 && trig != ScopeTrigger.Theta0)
        {
            trig = ScopeTrigger.Theta0;
            SelectedTrig = TrigChoices.First(c => c.Trig == ScopeTrigger.Theta0);
        }

        _activeCaptureIsIdStep = false;
        _stopAfterIdStepCapture = false;
        IsThreePhaseMode = true;
        IsIdStepMode = false;
        ApplyPlotTitles(idStep: false);
        BeginCapture(decim, trig, avg);
    }

    [RelayCommand]
    public void RunIdStepBenchmark()
    {
        if (!_transport.IsConnected)
        {
            _setFeedback("Chưa kết nối ESC", StatusTone.Warning);
            return;
        }
        int ampMa = Math.Clamp((int)Math.Round((double)(IdStepAmpMa ?? 1500m)), 100, 4000);
        int freqHz = Math.Clamp((int)Math.Round((double)(IdStepFreqHz ?? 100m)), 5, 500);

        _activeCaptureIsIdStep = true;
        _stopAfterIdStepCapture = true;
        IsIdStepMode = true;
        IsThreePhaseMode = false;
        ApplyPlotTitles(idStep: true);

        _setFeedback($"Đang đo đáp ứng bước dòng Id ({ampMa} mA @ {freqHz} Hz, 16 kHz Scope)...", StatusTone.Info);
        _transport.SendCommand(EscProtocol.BuildStop());
        _transport.SendCommand(EscProtocol.BuildFocIdSq(ampMa, freqHz));
        BeginCapture(decim: 1, trig: ScopeTrigger.Step, avg: 1);
    }

    public void OnScopeSample(ScopeSample samp)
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
            // Cap each batch to 12 so STM32 g_cmd_q (depth 20) never overflows!
            int limit = Math.Min(missing.Count, 12);
            for (int j = 0; j < limit; j++)
            {
                _transport.SendCommand(EscProtocol.BuildFocCapGet(missing[j]));
            }
            return;
        }
        RenderScopeData();
    }

    public void OnResponse(ProtocolResponse resp)
    {
        if (resp.Ok && resp.Tag == "CAP_STAT" && resp.Extra.Count >= 4)
        {
            if (_scopePollSub is null)
            {
                return;
            }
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
        }
        else if (EscProtocol.TryParsePerf(resp, out PerfSnapshot perf))
        {
            IsrPerfText = string.Create(CultureInfo.InvariantCulture, $"ISR: {perf.LastUs:0.0} / max {perf.MaxUs:0.0} us (OVR:{perf.Overruns})");
        }
        else if (!resp.Ok && (resp.Tag.StartsWith("CAP_", StringComparison.Ordinal) || resp.Tag == "NO_SCOPE" || resp.Tag == "FOC_ID_SQ_REJECT"))
        {
            StopPollingAndRepair();
            ScopeStatusText = $"Lỗi: {resp.Tag}";
            ScopeStatusTone = StatusTone.Warning;
            _setFeedback($"Lỗi Scope 16 kHz: {resp.Tag}", StatusTone.Warning);
        }
    }

    public void InjectDroppedIndicesForTest(params int[] droppedIndices)
    {
        foreach (int idx in droppedIndices)
        {
            _scopeByIdx.Remove(idx);
        }
        _repairRounds = 0;
        OnScopeDumpDone(EscProtocol.ScopeLen);
    }

    public void StopPollingAndRepair()
    {
        StopScopePolling();
        StopRepairTimer();
        _stopAfterIdStepCapture = false;
    }

    public void ClearPlots()
    {
        _scopeByIdx.Clear();
        Plot1Badge = "--";
        Plot2Badge = "--";
        Plot3Badge = "--";
        Plot4Badge = "--";
        Plot1 = MakeEmpty(PhaseUColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        Plot2 = MakeEmpty(PhaseVColor, null, "Iv", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        Plot3 = MakeEmpty(PhaseWColor, null, "Iw", null, "Thời gian (ms)", "Ampe (A)", 0.8, false);
        Plot4 = MakeEmpty(FftColor, null, "FFT", null, "Tần số (kHz)", "Biên độ (A)", 0.4, true, 4.0);
    }

    private void BeginCapture(int decim, ScopeTrigger trig, int avg)
    {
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

    private void ApplyPlotTitles(bool idStep)
    {
        if (idStep)
        {
            Plot1Title = "Đáp ứng bước dòng trục d - Id (16 kHz)";
            Plot2Title = "Dòng trục q - Iq (kiểm tra tách kênh)";
            Plot3Title = "Điện áp điều khiển Vd (V)";
            Plot4Title = "Dòng pha U - Iu (A)";
        }
        else
        {
            Plot1Title = "Dòng pha U - Iu (A)";
            Plot2Title = "Dòng pha V - Iv (A)";
            Plot3Title = "Dòng pha W - Iw (A)";
            Plot4Title = "Phổ FFT dòng pha Iu (0 - 4 kHz)";
        }
    }

    private void RenderScopeData()
    {
        StopRepairTimer();
        if (_stopAfterIdStepCapture)
        {
            _stopAfterIdStepCapture = false;
            _transport.SendCommand(EscProtocol.BuildStop());
        }

        if (_scopeByIdx.Count == 0)
        {
            ScopeStatusText = "Trống";
            ScopeStatusTone = StatusTone.Neutral;
            return;
        }

        ScopeSample[] ordered = _scopeByIdx.Values.ToArray();
        double dtMs = 1000.0 / Math.Max(1.0, _scopeFsHz);
        int n = ordered.Length;
        double[] tMs = new double[n];

        if (_activeCaptureIsIdStep)
        {
            double[] idA = new double[n];
            double[] idRefA = new double[n];
            double[] iqA = new double[n];
            double[] vdV = new double[n];
            double[] iuA = new double[n];
            double iqPeak = 0.0, vdPeak = 0.0, iuPeak = 0.0;

            for (int i = 0; i < n; i++)
            {
                tMs[i] = ordered[i].Idx * dtMs;
                idA[i] = ordered[i].IdMa * 0.001;
                idRefA[i] = ordered[i].Rpm * 0.001; // Firmware packs i_d_ref_ma into Rpm field
                iqA[i] = ordered[i].IqMa * 0.001;
                vdV[i] = ordered[i].VdMv * 0.001;
                iuA[i] = ordered[i].IuMa * 0.001;
                iqPeak = Math.Max(iqPeak, Math.Abs(iqA[i]));
                vdPeak = Math.Max(vdPeak, Math.Abs(vdV[i]));
                iuPeak = Math.Max(iuPeak, Math.Abs(iuA[i]));
            }

            IdStepResult step = TrajectoryMetrics.ComputeIdStepMetrics(ordered, _scopeFsHz);
            Plot1 = new PlotSeriesData(tMs, idA, idRefA, 0.8, false, PhaseUColor, IdRefColor, "Id thực", "Id đặt", "Thời gian (ms)", "Ampe (A)");
            Plot2 = new PlotSeriesData(tMs, iqA, null, 0.4, false, PhaseVColor, null, "Iq", null, "Thời gian (ms)", "Ampe (A)");
            Plot3 = new PlotSeriesData(tMs, vdV, null, 0.8, false, VdColor, null, "Vd", null, "Thời gian (ms)", "Volt (V)");
            Plot4 = new PlotSeriesData(tMs, iuA, null, 0.8, false, PhaseWColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)");

            Plot1Badge = step.Valid
                ? string.Create(CultureInfo.InvariantCulture, $"t_r {step.RiseTimeMs:0.00} ms")
                : "Chưa thấy bước";
            Plot2Badge = string.Create(CultureInfo.InvariantCulture, $"Max |Iq| {iqPeak:0.00} A");
            Plot3Badge = string.Create(CultureInfo.InvariantCulture, $"Peak {vdPeak:0.00} V");
            Plot4Badge = string.Create(CultureInfo.InvariantCulture, $"Peak {iuPeak:0.00} A");
            SummaryMetricsText = step.Valid
                ? string.Create(CultureInfo.InvariantCulture, $"Id Step: t_r(10-90%) {step.RiseTimeMs:0.00} ms | Vọt lố {step.OvershootPct:0.0}% | Đỉnh {step.PeakIdA:0.00} A")
                : "Đã chụp 512 mẫu Id Square Wave";
            _setFeedback($"Hoàn tất đo bước dòng Id 16 kHz ({Plot1Badge})", StatusTone.Success);
        }
        else
        {
            double[] iu = new double[n];
            double[] iv = new double[n];
            double[] iw = new double[n];
            double iuPeak = 0.0, ivPeak = 0.0, iwPeak = 0.0;

            for (int i = 0; i < n; i++)
            {
                tMs[i] = ordered[i].Idx * dtMs;
                iu[i] = ordered[i].IuMa * 0.001;
                iv[i] = ordered[i].IvMa * 0.001;
                iw[i] = ordered[i].IwMa * 0.001;
                iuPeak = Math.Max(iuPeak, Math.Abs(iu[i]));
                ivPeak = Math.Max(ivPeak, Math.Abs(iv[i]));
                iwPeak = Math.Max(iwPeak, Math.Abs(iw[i]));
            }

            Plot1 = new PlotSeriesData(tMs, iu, null, 0.8, false, PhaseUColor, null, "Iu", null, "Thời gian (ms)", "Ampe (A)");
            Plot2 = new PlotSeriesData(tMs, iv, null, 0.8, false, PhaseVColor, null, "Iv", null, "Thời gian (ms)", "Ampe (A)");
            Plot3 = new PlotSeriesData(tMs, iw, null, 0.8, false, PhaseWColor, null, "Iw", null, "Thời gian (ms)", "Ampe (A)");

            Plot1Badge = string.Create(CultureInfo.InvariantCulture, $"Peak {iuPeak:0.00} A");
            Plot2Badge = string.Create(CultureInfo.InvariantCulture, $"Peak {ivPeak:0.00} A");
            Plot3Badge = string.Create(CultureInfo.InvariantCulture, $"Peak {iwPeak:0.00} A");

            ScopeFftResult fft = ScopeFftAnalyzer.ComputeHannFftThd(iu, _scopeFsHz);
            int count4k = 0;
            while (count4k < fft.FreqsKhz.Length && fft.FreqsKhz[count4k] <= 4.0)
            {
                count4k++;
            }
            double[] fx = fft.FreqsKhz[..Math.Max(1, count4k)];
            double[] fy = fft.MagA[..Math.Max(1, count4k)];

            Plot4 = new PlotSeriesData(fx, fy, null, 0.4, true, FftColor, null, "FFT", null, "Tần số (kHz)", "Biên độ (A)", FixedXMax: 4.0);
            Plot4Badge = string.Create(CultureInfo.InvariantCulture, $"THD {fft.ThdPct:0.0}%");
            SummaryMetricsText = string.Create(
                CultureInfo.InvariantCulture,
                $"THD {fft.ThdPct:0.00}% | f1 {fft.F1Hz:0} Hz | H5/H7 {fft.H5Pct:0.0}/{fft.H7Pct:0.0}%");
            _setFeedback("Đã chụp xong sóng 3 pha 16 kHz & phổ FFT", StatusTone.Success);
        }

        int avg = _activeCaptureIsIdStep ? 1 : SelectedAvg.Avg;
        string avgTag = avg > 1 ? $" {avg}x" : "";
        bool full = n >= _expectedScopeCount;
        ScopeStatusText = $"{n}/{_expectedScopeCount}{avgTag}";
        ScopeStatusTone = full ? StatusTone.Success : StatusTone.Warning;
        _transport.SendCommand(EscProtocol.BuildFocPerf());
    }

    private void StartScopePolling()
    {
        StopScopePolling();
        int ticks = 0;
        _scopePollSub = Observable.Interval(TimeSpan.FromMilliseconds(80), _timeProvider)
            .Subscribe(_ => _runOnUi(() =>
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
        _scopeRepairSub = Observable.Timer(TimeSpan.FromMilliseconds(220), _timeProvider)
            .Subscribe(_ => _runOnUi(RenderScopeData));
    }

    private void StopRepairTimer()
    {
        _scopeRepairSub?.Dispose();
        _scopeRepairSub = null;
    }

    private static PlotSeriesData MakeEmpty(
        Color primary, Color? refColor, string pLabel, string? rLabel,
        string xLabel, string yLabel, double minSpan, bool floorZero, double? fixedXMax = null)
        => new([], [], null, minSpan, floorZero, primary, refColor, pLabel, rLabel, xLabel, yLabel, fixedXMax);

    public void Dispose()
    {
        StopPollingAndRepair();
    }
}

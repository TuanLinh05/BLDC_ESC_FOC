using System.Globalization;
using R3;

namespace EscDemoStudio.Core;

public readonly record struct CalibStageEvent(int StepIndex, int TotalSteps, string Message);

public sealed class AutoCalibCoordinator : IDisposable
{
    public const int TotalSteps = 5;

    private enum Stage
    {
        Idle,
        CalZero,
        IdentRsLs,
        PrepIdentFlux,
        IdentFlux,
        ProbeEnc,
        AlignEnc,
        QuerySummary,
    }

    private readonly IEscTransport _transport;
    private readonly TimeProvider _timeProvider;
    private readonly TimeSpan _stepTimeout;
    private readonly Subject<CalibStageEvent> _stageChanged = new();
    private readonly Subject<CalibResult> _completed = new();
    private readonly Subject<string> _failed = new();
    private readonly Subject<Unit> _cancelled = new();
    private readonly IDisposable _subscriptions;

    private IDisposable? _timeoutSub;
    private Stage _stage = Stage.Idle;
    private bool _sawActiveFoc;
    private TelemetryFrame? _lastTel;

    private (int U, int V, int W, int Tot) _zeroMv = (1650, 1650, 1650, 1650);
    private int _rsMohm = OptimizedPresets.FocDefaultRsMohm;
    private int _lsUh = OptimizedPresets.FocDefaultLsUh;
    private int _fluxUwb = OptimizedPresets.FocDefaultFluxUwb;
    private int _dtPm = 21;
    private int _idFlags;
    private bool _focIdentSupported = true;
    private bool _encPresent;
    private bool _encCal;
    private int _encZeroMdeg;
    private int _encDir = 1;
    private bool _gotFocId;
    private bool _gotEncInfo;
    private bool _gotInfo;
    private bool _dampedCfgApplied;

    public AutoCalibCoordinator(
        IEscTransport transport,
        TimeProvider? timeProvider = null,
        TimeSpan? stepTimeout = null)
    {
        _transport = transport;
        _timeProvider = timeProvider ?? TimeProvider.System;
        _stepTimeout = stepTimeout ?? TimeSpan.FromSeconds(6);

        var bag = Disposable.CreateBuilder();
        _transport.ResponseReceived.Subscribe(OnResponse).AddTo(ref bag);
        _transport.TelemetryReceived.Subscribe(OnTelemetry).AddTo(ref bag);
        _transport.FocReceived.Subscribe(OnFoc).AddTo(ref bag);
        _subscriptions = bag.Build();
    }

    public bool IsRunning => _stage != Stage.Idle;
    public CalibResult? LastResult { get; private set; }

    public Observable<CalibStageEvent> StageChanged => _stageChanged;
    public Observable<CalibResult> Completed => _completed;
    public Observable<string> Failed => _failed;
    public Observable<Unit> Cancelled => _cancelled;

    public bool Start()
    {
        if (IsRunning)
        {
            return false;
        }
        if (!_transport.IsConnected)
        {
            _failed.OnNext("Chưa kết nối ESC - hãy kết nối cổng COM hoặc MOCK_SIM trước.");
            return false;
        }
        if (_lastTel is { Mode: EscMode.Fault })
        {
            _failed.OnNext("ESC đang chốt lỗi FAULT - hãy bấm Xóa lỗi trước khi Auto Calib.");
            return false;
        }
        if (_lastTel is { Mode: not EscMode.Idle })
        {
            _failed.OnNext("Hãy dừng động cơ về IDLE trước khi chạy Auto Calib.");
            return false;
        }

        ResetSessionFields();
        EnterStage(Stage.CalZero, 1, "Bước 1/5: Hiệu chuẩn điểm 0A cảm biến INA240...");
        _transport.SendCommand(EscProtocol.BuildCalZero());
        return true;
    }

    public void Cancel()
    {
        if (!IsRunning)
        {
            return;
        }
        CancelTimeout();
        _stage = Stage.Idle;
        _transport.SendCommand(EscProtocol.BuildStop());
        RestoreNominalCfgIfDamped();
        _cancelled.OnNext(Unit.Default);
    }

    private void ResetSessionFields()
    {
        _sawActiveFoc = false;
        _rsMohm = OptimizedPresets.FocDefaultRsMohm;
        _lsUh = OptimizedPresets.FocDefaultLsUh;
        _fluxUwb = OptimizedPresets.FocDefaultFluxUwb;
        _dtPm = 21;
        _idFlags = 0;
        _focIdentSupported = true;
        _encPresent = false;
        _encCal = false;
        _encZeroMdeg = 0;
        _encDir = 1;
        _gotFocId = false;
        _gotEncInfo = false;
        _gotInfo = false;
        _dampedCfgApplied = false;
    }

    private void RestoreNominalCfgIfDamped()
    {
        if (!_dampedCfgApplied)
        {
            return;
        }
        _dampedCfgApplied = false;
        int rsSafe = Math.Clamp(_rsMohm, 10, 20000);
        int lsSafe = Math.Clamp(_lsUh, 3, 50000);
        int flSafe = Math.Clamp(_fluxUwb, 50, 200000);
        _transport.SendCommand(EscProtocol.BuildFocCfg(
            OptimizedPresets.FocPolePairs,
            rsSafe,
            lsSafe,
            flSafe,
            OptimizedPresets.FocCurrBwHz,
            OptimizedPresets.FocIqMaxMa,
            OptimizedPresets.FocObsBwRads));
    }

    private void EnterStage(Stage stage, int stepIndex, string message)
    {
        _stage = stage;
        _sawActiveFoc = false;
        ArmTimeout(stage);
        _stageChanged.OnNext(new CalibStageEvent(stepIndex, TotalSteps, message));
    }

    private void ArmTimeout(Stage expectedStage)
    {
        CancelTimeout();
        _timeoutSub = Observable.Timer(_stepTimeout, _timeProvider)
            .Subscribe(_ =>
            {
                if (_stage == expectedStage)
                {
                    _transport.SendCommand(EscProtocol.BuildStop());
                    Abort($"Quá thời gian chờ ở bước {expectedStage}. Kiểm tra nguồn 12V và kết nối động cơ.");
                }
            });
    }

    private void CancelTimeout()
    {
        _timeoutSub?.Dispose();
        _timeoutSub = null;
    }

    private void Abort(string reason)
    {
        CancelTimeout();
        _stage = Stage.Idle;
        RestoreNominalCfgIfDamped();
        _failed.OnNext(reason);
    }

    private void OnTelemetry(TelemetryFrame tel)
    {
        _lastTel = tel;
        if (!IsRunning)
        {
            return;
        }
        if (tel.Mode == EscMode.Fault)
        {
            string faults = EscProtocol.DecodeFaults(tel.FaultMask);
            Abort($"Lỗi phần cứng ({faults}) ở bước {_stage}. Bấm Xóa lỗi rồi thử lại.");
            return;
        }
        if (tel.Mode == EscMode.Foc && _stage is Stage.IdentRsLs or Stage.IdentFlux or Stage.AlignEnc)
        {
            _sawActiveFoc = true;
            return;
        }
        if (_sawActiveFoc && tel.Mode == EscMode.Idle)
        {
            AdvanceAfterActiveFocCompleted();
        }
    }

    private void OnFoc(FocFrame foc)
    {
        if (!IsRunning)
        {
            return;
        }
        if (_stage == Stage.IdentRsLs)
        {
            if (foc.State == FocState.IdentRs)
            {
                _sawActiveFoc = true;
            }
            else if (_sawActiveFoc && foc.State == FocState.Idle)
            {
                StartPrepIdentFlux();
            }
        }
        else if (_stage == Stage.IdentFlux)
        {
            if (foc.State == FocState.IdentFlux)
            {
                _sawActiveFoc = true;
            }
            else if (_sawActiveFoc && foc.State == FocState.Idle)
            {
                StartProbeEnc();
            }
        }
        else if (_stage == Stage.AlignEnc)
        {
            if (foc.State == FocState.AlignEnc)
            {
                _sawActiveFoc = true;
            }
            else if (_sawActiveFoc && foc.State == FocState.Idle)
            {
                StartQuerySummary();
            }
        }
    }

    private void AdvanceAfterActiveFocCompleted()
    {
        switch (_stage)
        {
            case Stage.IdentRsLs:
                StartPrepIdentFlux();
                break;
            case Stage.IdentFlux:
                StartProbeEnc();
                break;
            case Stage.AlignEnc:
                StartQuerySummary();
                break;
        }
    }

    private void OnResponse(ProtocolResponse resp)
    {
        if (!IsRunning || resp.Tag == "PING")
        {
            return;
        }

        if (_stage == Stage.CalZero)
        {
            if (resp.Ok && resp.Tag == "CAL_DONE")
            {
                if (resp.Extra.Count >= 4 &&
                    int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int z0) &&
                    int.TryParse(resp.Extra[1], CultureInfo.InvariantCulture, out int z1) &&
                    int.TryParse(resp.Extra[2], CultureInfo.InvariantCulture, out int z2) &&
                    int.TryParse(resp.Extra[3], CultureInfo.InvariantCulture, out int z3))
                {
                    _zeroMv = (z0, z1, z2, z3);
                }
                StartIdentRs();
            }
            else if (!resp.Ok)
            {
                Abort($"Hiệu chuẩn 0A thất bại: {resp.Tag}");
            }
            return;
        }

        if (_stage == Stage.PrepIdentFlux)
        {
            if (EscProtocol.TryParseFocId(resp, out FocIdSnapshot id))
            {
                _rsMohm = id.RsMohm;
                _lsUh = id.LsUh;
                _fluxUwb = id.FluxUwb;
                _dtPm = id.DtPm;
                _idFlags = id.Flags;
                // Temporarily use passive-damped 60 Hz current BW & 1.5 A cap during open-loop I-f Flux ID
                // so light rotors (A2212) keep natural Rs electromagnetic damping and never pull out of sync!
                int rsSafe = Math.Clamp(_rsMohm, 10, 20000);
                int lsSafe = Math.Clamp(_lsUh, 3, 50000);
                int flSafe = Math.Clamp(_fluxUwb, 50, 200000);
                _transport.SendCommand(EscProtocol.BuildFocCfg(
                    OptimizedPresets.FocPolePairs,
                    rsSafe,
                    lsSafe,
                    flSafe,
                    currBwHz: 60,
                    iqMaxMa: 1500,
                    obsBwRads: OptimizedPresets.FocObsBwRads));
                _dampedCfgApplied = true;
                StartIdentFlux();
            }
            else if (!resp.Ok)
            {
                StartIdentFlux();
            }
            return;
        }

        if (_stage is Stage.IdentRsLs or Stage.IdentFlux)
        {
            if (!resp.Ok && resp.Tag == "UNKNOWN")
            {
                _focIdentSupported = false;
                FinishCalibration(applyFoc: false);
            }
            else if (!resp.Ok)
            {
                Abort($"Nhận dạng động cơ bị từ chối: {resp.Tag}");
            }
            return;
        }

        if (_stage == Stage.ProbeEnc)
        {
            if (EscProtocol.TryParseEncInfo(resp, out EncInfoSnapshot enc))
            {
                _encPresent = enc.Present;
                _encCal = enc.Calibrated;
                _encZeroMdeg = enc.ZeroMdeg;
                _encDir = enc.Direction;
                if (enc.Present)
                {
                    StartAlignEnc();
                }
                else
                {
                    StartQuerySummary();
                }
            }
            else if (!resp.Ok)
            {
                StartQuerySummary();
            }
            return;
        }

        if (_stage == Stage.AlignEnc)
        {
            if (!resp.Ok)
            {
                // If encoder alignment is rejected, continue cleanly to summary in sensorless mode.
                StartQuerySummary();
            }
            return;
        }

        if (_stage == Stage.QuerySummary)
        {
            HandleSummaryResponse(resp);
        }
    }

    private void HandleSummaryResponse(ProtocolResponse resp)
    {
        if (EscProtocol.TryParseFocId(resp, out FocIdSnapshot id))
        {
            _rsMohm = id.RsMohm;
            _lsUh = id.LsUh;
            _fluxUwb = id.FluxUwb;
            _dtPm = id.DtPm;
            _idFlags = id.Flags;
            _gotFocId = true;
        }
        else if (EscProtocol.TryParseEncInfo(resp, out EncInfoSnapshot enc))
        {
            _encPresent = enc.Present;
            _encCal = enc.Calibrated;
            _encZeroMdeg = enc.ZeroMdeg;
            _encDir = enc.Direction;
            _gotEncInfo = true;
        }
        else if (EscProtocol.TryParseInfo(resp, out _))
        {
            _gotInfo = true;
        }
        else if (!resp.Ok && resp.Tag == "UNKNOWN")
        {
            if (!_gotFocId)
            {
                _gotFocId = true;
            }
            else if (!_gotEncInfo)
            {
                _gotEncInfo = true;
            }
            else
            {
                _gotInfo = true;
            }
        }

        if (_gotFocId && _gotEncInfo && _gotInfo)
        {
            FinishCalibration(applyFoc: true);
        }
    }

    private void StartIdentRs()
    {
        EnterStage(Stage.IdentRsLs, 2, "Bước 2/5: Đang đo điện trở pha Rs và điện cảm Ls...");
        _transport.SendCommand(EscProtocol.BuildFocIdent());
    }

    private void StartPrepIdentFlux()
    {
        EnterStage(Stage.PrepIdentFlux, 3, "Bước 3/5: Chuẩn bị nhận dạng từ thông nam châm (psi_f)...");
        _transport.SendCommand(EscProtocol.BuildFocGetId());
    }

    private void StartIdentFlux()
    {
        EnterStage(Stage.IdentFlux, 3, "Bước 3/5: Đang nhận dạng từ thông nam châm (psi_f)...");
        _transport.SendCommand(EscProtocol.BuildFocIdentFlux());
    }

    private void StartProbeEnc()
    {
        EnterStage(Stage.ProbeEnc, 4, "Bước 4/5: Kiểm tra & căn chỉnh góc điện MT6701...");
        _transport.SendCommand(EscProtocol.BuildEncInfo());
    }

    private void StartAlignEnc()
    {
        EnterStage(Stage.AlignEnc, 4, "Bước 4/5: Đang căn chỉnh điểm 0 điện & chiều quay MT6701...");
        _transport.SendCommand(EscProtocol.BuildFocAlign());
    }

    private void StartQuerySummary()
    {
        EnterStage(Stage.QuerySummary, 5, "Bước 5/5: Đồng bộ thông số v3.9 & cấu hình vòng điều khiển...");
        _transport.SendCommand(EscProtocol.BuildFocGetId());
        _transport.SendCommand(EscProtocol.BuildEncInfo());
        _transport.SendCommand(EscProtocol.BuildFocHomeInfo());
        _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        _transport.SendCommand(EscProtocol.BuildInfo());
    }

    private void FinishCalibration(bool applyFoc)
    {
        CancelTimeout();
        _stage = Stage.Idle;
        _dampedCfgApplied = false;

        if (applyFoc)
        {
            foreach (string frame in OptimizedPresets.BuildOptimizedFocFrames(_rsMohm, _lsUh, _fluxUwb, includeCfg: true))
            {
                _transport.SendCommand(frame);
            }
            _transport.SendCommand(EscProtocol.BuildFocPosInfo());
        }

        int vdda = _lastTel?.VddaMv ?? EscProtocol.DefaultVddaMv;
        int vbus = _lastTel?.VBusMv ?? 12100;
        var res = new CalibResult(
            Calibrated: true,
            VddaMv: vdda,
            VBusMv: vbus,
            ZeroU: _zeroMv.U,
            ZeroV: _zeroMv.V,
            ZeroW: _zeroMv.W,
            ZeroTot: _zeroMv.Tot,
            RsMohm: _rsMohm,
            LsUh: _lsUh,
            FluxUwb: _fluxUwb,
            DtPm: _dtPm,
            IdFlags: _idFlags,
            EncPresent: _encPresent,
            EncCalibrated: _encCal,
            EncZeroMdeg: _encZeroMdeg,
            EncDir: _encDir,
            FocIdentSupported: _focIdentSupported);
        LastResult = res;
        _completed.OnNext(res);
    }

    public void Dispose()
    {
        CancelTimeout();
        _subscriptions.Dispose();
        _stageChanged.Dispose();
        _completed.Dispose();
        _failed.Dispose();
        _cancelled.Dispose();
    }
}

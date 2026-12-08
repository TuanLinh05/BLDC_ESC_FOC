using System.Globalization;
using R3;

namespace EscStudio.Core;

public readonly record struct CalibStageEvent(int StepIndex, int TotalSteps, string Message);

public sealed class AutoCalibCoordinator : IDisposable
{
    public const int TotalSteps = 4;

    private enum Stage
    {
        Idle,
        CalZero,
        IdentRsLs,
        IdentFlux,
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
    private bool _gotFocId;
    private bool _gotEncInfo;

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
        EnterStage(Stage.CalZero, 1, "Bước 1/4: Hiệu chuẩn điểm 0A cảm biến INA240...");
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
        _gotFocId = false;
        _gotEncInfo = false;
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
            Abort("Phát hiện lỗi phần cứng (FAULT) trong quá trình Auto Calib.");
            return;
        }
        if (_sawActiveFoc && tel.Mode == EscMode.Idle)
        {
            if (_stage == Stage.IdentRsLs)
            {
                StartIdentFlux();
            }
            else if (_stage == Stage.IdentFlux)
            {
                StartQuerySummary();
            }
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
                StartIdentFlux();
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
                StartQuerySummary();
            }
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

        if (_stage == Stage.QuerySummary)
        {
            HandleSummaryResponse(resp);
        }
    }

    private void HandleSummaryResponse(ProtocolResponse resp)
    {
        if (resp.Ok && resp.Tag == "FOC_ID" && resp.Extra.Count >= 5)
        {
            if (int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int rs))
            {
                _rsMohm = rs;
            }
            if (int.TryParse(resp.Extra[1], CultureInfo.InvariantCulture, out int ls))
            {
                _lsUh = ls;
            }
            if (int.TryParse(resp.Extra[2], CultureInfo.InvariantCulture, out int fl))
            {
                _fluxUwb = fl;
            }
            if (int.TryParse(resp.Extra[3], CultureInfo.InvariantCulture, out int dt))
            {
                _dtPm = dt;
            }
            if (int.TryParse(resp.Extra[4], NumberStyles.HexNumber, CultureInfo.InvariantCulture, out int flags))
            {
                _idFlags = flags;
            }
            _gotFocId = true;
        }
        else if (resp.Ok && resp.Tag == "ENC_INFO" && resp.Extra.Count >= 6)
        {
            if (int.TryParse(resp.Extra[0], CultureInfo.InvariantCulture, out int pres))
            {
                _encPresent = pres != 0;
            }
            if (int.TryParse(resp.Extra[3], CultureInfo.InvariantCulture, out int cal))
            {
                _encCal = cal != 0;
            }
            _gotEncInfo = true;
        }
        else if (!resp.Ok && resp.Tag == "UNKNOWN")
        {
            if (!_gotFocId)
            {
                _gotFocId = true;
            }
            else
            {
                _gotEncInfo = true;
            }
        }

        if (_gotFocId && _gotEncInfo)
        {
            FinishCalibration(applyFoc: true);
        }
    }

    private void StartIdentRs()
    {
        EnterStage(Stage.IdentRsLs, 2, "Bước 2/4: Đang đo điện trở Rs và điện cảm Ls...");
        _transport.SendCommand(EscProtocol.BuildFocIdent());
    }

    private void StartIdentFlux()
    {
        EnterStage(Stage.IdentFlux, 3, "Bước 3/4: Đang nhận dạng từ thông nam châm...");
        _transport.SendCommand(EscProtocol.BuildFocIdentFlux());
    }

    private void StartQuerySummary()
    {
        EnterStage(Stage.QuerySummary, 4, "Bước 4/4: Nạp cấu hình tối ưu 6-Step & FOC...");
        _transport.SendCommand(EscProtocol.BuildFocGetId());
        _transport.SendCommand(EscProtocol.BuildEncInfo());
        _transport.SendCommand(EscProtocol.BuildInfo());
    }

    private void FinishCalibration(bool applyFoc)
    {
        CancelTimeout();
        _stage = Stage.Idle;

        foreach (string frame in OptimizedPresets.BuildOptimized6StepFrames())
        {
            _transport.SendCommand(frame);
        }
        if (applyFoc)
        {
            foreach (string frame in OptimizedPresets.BuildOptimizedFocFrames(_rsMohm, _lsUh, _fluxUwb, includeCfg: true))
            {
                _transport.SendCommand(frame);
            }
        }

        int vdda = _lastTel?.VddaMv ?? EscProtocol.DefaultVddaMv;
        int vbus = _lastTel?.VBusMv ?? 12000;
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

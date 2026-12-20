using System.Globalization;

namespace EscDemoStudio.Core;

public enum LoadPreset
{
    NoLoad,
    A2212Motor,
    A2212HeavyProp,
    Load10OhmUV,
}

public sealed record LoadPresetChoice(LoadPreset Preset, string Label);

public sealed class EscBoardSimulator
{
    private static readonly int[] Step6HiPhase = [0, 1, 1, 2, 2, 0];
    private static readonly int[] Step6LoPhase = [2, 2, 0, 0, 1, 1];
    private static readonly int[] ChimeDurationsMs = [1050, 2150, 3150, 3950];

    public static readonly IReadOnlyList<LoadPresetChoice> AllLoadChoices =
    [
        new(LoadPreset.A2212Motor, "Motor A2212 1000KV + MT6701"),
        new(LoadPreset.A2212HeavyProp, "A2212 + Tải quán tính (Prop)"),
        new(LoadPreset.NoLoad, "Không tải (Hở 3 pha)"),
        new(LoadPreset.Load10OhmUV, "Tải giả 10 Ohm (U - V)"),
    ];

    private sealed record NvmSlot(
        int Seq,
        int Slot,
        bool Calibrated,
        int[] CalZeroMv,
        int RsMohm,
        int LsUh,
        int FluxUwb,
        int ObsDtPm,
        bool IdentDone,
        bool IdentLsDone,
        bool IdentFluxDone,
        bool EncCal,
        double EncZeroRad,
        int EncDir,
        bool HomeCal,
        double HomeZeroRad,
        int BootSongId,
        int PosKpMrpmDeg,
        int PosKiMrpmDegs,
        int PosKdMilli,
        int PosMaxRpm,
        int ImaxMa,
        int VminMv,
        int VmaxMv,
        int MaxDutyPm);

    private readonly Random _rng = new(42);
    private readonly List<string> _pendingLines = [];
    private readonly double[] _hwZeroMv;
    private readonly int[] _calZeroMv;
    private readonly List<ScopeSample> _scopeSamples = [];
    private readonly short[] _cogLutMa = new short[EscProtocol.CoggingBinCount];

    public double VBusV { get; set; }
    public int VddaMv { get; }
    public LoadPreset Load { get; set; }
    public double NoiseLsb { get; }
    public int TMs { get; private set; }
    public EscMode Mode { get; private set; } = EscMode.Idle;
    public uint FaultMask { get; private set; }
    public int StreamMs { get; private set; } = 50;
    public bool Calibrated { get; private set; }

    // Safety limits (match esc_types.h v3.9 defaults)
    private int _imaxMa = 10000;
    private int _vminMv = 9000;
    private int _vmaxMv = 15500;
    private int _maxDutyPm = 600;
    private int _hbTimeoutMs = 600;
    private int _lastHbMs;
    private bool _hbSeen;

    // FOC core state
    private FocState _focState = FocState.Idle;
    private FocSensorMode _focSensor = FocSensorMode.Mt6701;
    private FocState _focTargetMode = FocState.ClosedRpm;
    private int _focDir;
    private double _focThetaRad;
    private double _focRpmF;
    private double _focTargetRpm;
    private double _focOpenVqV;
    private double _focOpenErpm;
    private double _focIdA;
    private double _focIqA;
    private double _focIqRefA;
    private double _focVdV;
    private double _focVqV;
    private bool _focObsLocked;
    private int _focElapsedMs;
    private double _focSpdInt;

    // Motor & controller parameters (v3.9 defaults)
    private int _focPolePairs = OptimizedPresets.FocPolePairs;
    private int _focRsMohm = OptimizedPresets.FocDefaultRsMohm;
    private int _focLsUh = OptimizedPresets.FocDefaultLsUh;
    private int _focFluxUwb = OptimizedPresets.FocDefaultFluxUwb;
    private int _focObsDtPm = 21;
    private int _focCurrBwHz = OptimizedPresets.FocCurrBwHz;
    private int _focIqMaxMa = OptimizedPresets.FocIqMaxMa;
    private int _focObsBwRads = OptimizedPresets.FocObsBwRads;
    private int _focSpdKpUa = OptimizedPresets.FocSpdKpUaPerRpm;
    private int _focSpdKiUa = OptimizedPresets.FocSpdKiUaPerRpms;
    private int _focSlewRpmS = OptimizedPresets.FocSlewRpmS;
    private int _focFwMaxMa = OptimizedPresets.FocFwMaxMa;
    private int _focRegenStartMv = OptimizedPresets.FocRegenStartMv;
    private int _focRegenMaxMv = OptimizedPresets.FocRegenMaxMv;
    private int _focFlyEn = 1;
    private int _focDobBwHz = OptimizedPresets.FocDobBwHz;
    private int _focJ0p1Ukgm2 = OptimizedPresets.FocJ0p1Ukgm2;
    private int _focModMaxPm = OptimizedPresets.FocModMaxPm;
    private int _focDeadtimePm = OptimizedPresets.FocDeadtimePm;
    private int _focH6KrMohm = OptimizedPresets.FocH6KrMohm;
    private int _focDelayCompEn = 1;

    // Identification flags
    private bool _focIdentDone;
    private bool _focIdentLsDone;
    private bool _focIdentFluxDone;

    // MT6701, Position, Home & Trajectory state
    private bool _encPresent = true;
    private bool _encCalibrated;
    private double _encZeroRad = 184.526 * Math.PI / 180.0;
    private int _encDir = 1;
    private bool _homeCalibrated;
    private double _homeZeroRad;
    private double _posMechRad;
    private double _posTargetRad;
    private int _posKpMrpmDeg = OptimizedPresets.PosKpMrpmDeg;
    private int _posKiMrpmDegs = OptimizedPresets.PosKiMrpmDegs;
    private int _posKdMilli = OptimizedPresets.PosKdMilli;
    private int _posMaxRpm = OptimizedPresets.PosMaxRpm;

    private TrajectoryType _trajType = TrajectoryType.Step;
    private bool _trajActive;
    private double _trajStartRad;
    private double _trajAmpRad;
    private double _trajParam;
    private double _trajFfGain;
    private double _trajElapsedS;
    private double _trajVelRefRpm;
    private int _step6Sector = 1;
    private int _step6HiLoCode;
    private double _step6Duty;
    private double _step6DutyInt;

    // Id square wave benchmark
    private double _idSqAmpA = 1.5;
    private double _idSqFreqHz = 100.0;

    // Anti-Cogging 256-bin LUT
    private bool _cogValid;
    private bool _cogEnabled;
    private int _cogPeakMa;
    private int _cogRmsMa;
    private int _cogProgressPct;

    // Polyphonic Chime & NVM
    private int _bootSongId = 1;
    private int _activeChimeSong = 1;
    private NvmSlot? _savedNvm;
    private int _nvmSeq;
    private int _nvmSlot;

    // Scope & ISR Perf
    private int _scopeState;
    private int _scopeDecim = 1;
    private int _scopeTrig;
    private int _scopeAvg = 1;
    private int _isrLast0p1Us = 264;
    private int _isrMax0p1Us = 328;
    private int _isrOverruns;
    private int _dmaRateHz = 15998;

    public EscBoardSimulator(
        double vBusV = 12.1,
        int vddaMv = 3300,
        LoadPreset load = LoadPreset.A2212Motor,
        double noiseLsb = 1.2,
        bool encPresent = true)
    {
        VBusV = vBusV;
        VddaMv = vddaMv;
        Load = load;
        NoiseLsb = noiseLsb;
        _encPresent = encPresent;
        double half = vddaMv / 2.0;
        _hwZeroMv = [half, half, half, half];
        int halfInt = vddaMv / 2;
        _calZeroMv = [halfInt, halfInt, halfInt, halfInt];
    }

    public bool EncPresent
    {
        get => _encPresent;
        set => _encPresent = value;
    }

    public IReadOnlyList<string> DrainPendingLines()
    {
        if (_pendingLines.Count == 0)
        {
            return [];
        }
        string[] copy = [.. _pendingLines];
        _pendingLines.Clear();
        return copy;
    }

    public void Step(int dtMs)
    {
        int remaining = Math.Max(0, dtMs);
        while (remaining > 0)
        {
            int inc = Math.Min(5, remaining);
            TMs += inc;
            remaining -= inc;

            bool active = Mode is EscMode.Static or EscMode.Pwm or EscMode.Step6 or EscMode.Sensorless or EscMode.Foc;
            uint faults = CheckFaults(checkUvp: active);
            if (faults != 0)
            {
                LatchFault(faults);
                continue;
            }
            if (!active)
            {
                continue;
            }

            bool isChime = Mode == EscMode.Foc && _focState == FocState.Chime;
            if (!isChime && _hbSeen && (TMs - _lastHbMs) > _hbTimeoutMs)
            {
                LatchFault((uint)EscFault.Watchdog);
                continue;
            }

            if (Mode == EscMode.Foc && _focState != FocState.Idle)
            {
                StepFoc(inc);
                if (Mode == EscMode.Foc && (_trajActive || _focState == FocState.Step6Pos))
                {
                    _pendingLines.Add(FormatTrajectory());
                }
            }
        }
    }

    public string HandleCommand(string line)
    {
        try
        {
            return HandleCommandInner(line);
        }
        catch (FormatException)
        {
            return EscProtocol.WrapFrame("ERR,PARAM");
        }
        catch (OverflowException)
        {
            return EscProtocol.WrapFrame("ERR,PARAM");
        }
    }

    public string FormatTelemetry()
    {
        var (raw, zcdMask, iPhMa, iTotMa, vBusMv, vPhMv) = SolvePhysics();
        uint fet = GetFetMask();
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"TEL,{TMs},{(int)Mode},{FaultMask:X2},{fet:X2},{zcdMask:X2}," +
            $"{raw[0]},{raw[1]},{raw[2]},{raw[3]},{raw[4]},{raw[5]},{raw[6]},{raw[7]},{VddaMv}," +
            $"{iPhMa[0]},{iPhMa[1]},{iPhMa[2]},{iTotMa},{vBusMv},{vPhMv[0]},{vPhMv[1]},{vPhMv[2]}"));
    }

    public string FormatFoc()
    {
        double twoPi = 2.0 * Math.PI;
        double mod = ((_focThetaRad % twoPi) + twoPi) % twoPi;
        int thetaMdeg = (int)Math.Round(mod * (180000.0 / Math.PI));
        bool locked = _focSensor == FocSensorMode.Mt6701 ? _encCalibrated : _focObsLocked;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"FOC,{TMs},{(int)_focState},{(int)_focSensor},{thetaMdeg}," +
            $"{(int)Math.Round(_focRpmF)},{(int)Math.Round(_focIdA * 1000.0)}," +
            $"{(int)Math.Round(_focIqA * 1000.0)},{(int)Math.Round(_focIqRefA * 1000.0)}," +
            $"{(int)Math.Round(_focVdV * 1000.0)},{(int)Math.Round(_focVqV * 1000.0)}," +
            $"{(locked ? 1 : 0)}"));
    }

    public string FormatTrajectory()
    {
        int posRefMdeg = (int)Math.Round(_posTargetRad * (180000.0 / Math.PI));
        int posMdeg = (int)Math.Round(_posMechRad * (180000.0 / Math.PI));
        int velRefDrpm = (int)Math.Round(_trajVelRefRpm * 10.0);
        int velDrpm = (int)Math.Round(_focRpmF * 10.0);
        int idMa = (int)Math.Round(_focIdA * 1000.0);
        int iqMa = (int)Math.Round(_focIqA * 1000.0);
        int sec = _focState == FocState.Step6Pos
            ? _step6Sector
            : ((int)Math.Floor(Wrap2Pi(_focThetaRad) * (6.0 / (2.0 * Math.PI))) % 6) + 1;
        int hilo = _focState == FocState.Step6Pos ? _step6HiLoCode : 0;
        int dutyPm = _focState == FocState.Step6Pos ? (int)Math.Round(_step6Duty * 1000.0) : 0;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"TRJ,{TMs},{posRefMdeg},{posMdeg},{velRefDrpm},{velDrpm},{idMa},{iqMa},{sec},{hilo},{dutyPm}"));
    }

    private string HandleCommandInner(string line)
    {
        string stripped = line.Trim();
        string payload;
        if (stripped == "STOP")
        {
            payload = "STOP";
        }
        else if (!EscProtocol.TryVerifyFrame(stripped, out payload))
        {
            return EscProtocol.WrapFrame("ERR,CRC");
        }

        string[] tok = payload.Split(',');
        string cmd = tok[0];

        return cmd switch
        {
            "STOP" => HandleStop(),
            "PING" => HandlePing(),
            "CLEAR" => HandleClear(),
            "INFO" => HandleInfo(),
            "LIMIT" when tok.Length == 5 => HandleLimit(tok),
            "CAL_ZERO" => HandleCalZero(),
            "STREAM" when tok.Length == 2 => HandleStream(tok),
            "FOC_OPEN" when tok.Length == 4 => HandleFocOpen(tok),
            "FOC_IQ" when tok.Length == 3 => HandleFocIq(tok),
            "FOC_RPM" when tok.Length == 4 => HandleFocRpm(tok),
            "FOC_POS" when tok.Length == 2 => HandleFocPos(tok),
            "FOC_POS_ZERO" => HandleFocPosZero(),
            "FOC_HOME_SET" => HandleFocHomeSet(),
            "FOC_HOME_INFO" => HandleFocHomeInfo(),
            "FOC_POS_CFG" when tok.Length == 5 => HandleFocPosCfg(tok),
            "FOC_POS_INFO" => HandleFocPosInfo(),
            "FOC_TRAJ" when tok.Length == 5 => HandleTraj(tok, useStep6: false),
            "STEP6_TRAJ" when tok.Length == 5 => HandleTraj(tok, useStep6: true),
            "FOC_CAL_COGGING" => HandleCalCogging(),
            "FOC_COG_EN" when tok.Length == 2 => HandleCogEn(tok),
            "FOC_COG_INFO" => HandleCogInfo(),
            "FOC_COG_GET" when tok.Length == 2 => HandleCogGet(tok),
            "FOC_ID_SQ" when tok.Length == 3 => HandleIdSq(tok),
            "FOC_CHIME" when tok.Length is 1 or 2 => HandleChime(tok),
            "FOC_BOOTSONG" when tok.Length == 2 => HandleBootSong(tok),
            "FOC_IDENT" => HandleIdentRs(),
            "FOC_IDENT_FLUX" => HandleIdentFlux(),
            "FOC_ALIGN" => HandleAlignEnc(),
            "FOC_GET_ID" => HandleGetId(),
            "ENC_INFO" => HandleEncInfo(),
            "FOC_CFG" when tok.Length == 8 => HandleFocCfg(tok),
            "FOC_PI" when tok.Length == 3 => HandleFocPi(tok),
            "FOC_ADV" when tok.Length == 6 => HandleFocAdv(tok),
            "FOC_V4" when tok.Length == 4 => HandleFocV4(tok),
            "FOC_V5" when tok.Length == 4 => HandleFocV5(tok),
            "FOC_PERF" when tok.Length is 1 or 2 => HandlePerf(tok),
            "FOC_CAP" when tok.Length is 3 or 4 => HandleScopeCap(tok),
            "FOC_CAP_STAT" => HandleScopeStat(),
            "FOC_CAP_GET" when tok.Length == 2 => HandleScopeGet(tok),
            "FOC_CAP_DUMP" => HandleScopeDump(),
            "FOC_SAVE" => HandleNvmSave(),
            "FOC_LOAD" => HandleNvmLoad(),
            "FOC_NVM_RESET" => HandleNvmReset(),
            _ => EscProtocol.WrapFrame("ERR,UNKNOWN"),
        };
    }

    private string HandleStop()
    {
        ClearOutputs();
        if (Mode != EscMode.Fault)
        {
            Mode = EscMode.Idle;
        }
        return EscProtocol.WrapFrame("OK,STOP");
    }

    private string HandlePing()
    {
        _lastHbMs = TMs;
        _hbSeen = true;
        return EscProtocol.WrapFrame("OK,PING");
    }

    private string HandleClear()
    {
        if (CheckFaults(checkUvp: false) != 0)
        {
            return EscProtocol.WrapFrame("ERR,CLEAR_UNSAFE");
        }
        ClearOutputs();
        FaultMask = 0;
        Mode = EscMode.Idle;
        _lastHbMs = TMs;
        _hbSeen = true;
        return EscProtocol.WrapFrame("OK,CLEAR");
    }

    private string HandleInfo()
        => EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,INFO,3.9.1-foc-f401-sim,{_imaxMa},{_vminMv},{_vmaxMv},{_maxDutyPm}," +
            $"{(Calibrated ? 1 : 0)},{_calZeroMv[0]},{_calZeroMv[1]},{_calZeroMv[2]},{_calZeroMv[3]}"));

    private string HandleLimit(string[] tok)
    {
        int imax = ParseI(tok[1]), vmin = ParseI(tok[2]), vmax = ParseI(tok[3]), maxDuty = ParseI(tok[4]);
        if (imax < 200 || imax > 30000 || vmin < 4000 || vmin >= vmax || vmax > 17000 || maxDuty < 50 || maxDuty > 950)
        {
            return EscProtocol.WrapFrame("ERR,LIMIT_RANGE");
        }
        _imaxMa = imax;
        _vminMv = vmin;
        _vmaxMv = vmax;
        _maxDutyPm = maxDuty;
        return EscProtocol.WrapFrame("OK,LIMIT");
    }

    private string HandleCalZero()
    {
        if (Mode != EscMode.Idle)
        {
            return EscProtocol.WrapFrame("ERR,CAL_NOT_IDLE");
        }
        for (int i = 0; i < 4; i++)
        {
            _calZeroMv[i] = (int)Math.Round(_hwZeroMv[i]);
        }
        Calibrated = true;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,CAL_DONE,{_calZeroMv[0]},{_calZeroMv[1]},{_calZeroMv[2]},{_calZeroMv[3]}"));
    }

    private string HandleStream(string[] tok)
    {
        int period = ParseI(tok[1]);
        if (period != 0 && (period < 20 || period > 1000))
        {
            return EscProtocol.WrapFrame("ERR,STREAM_RANGE");
        }
        StreamMs = period;
        return EscProtocol.WrapFrame("OK,STREAM");
    }

    private string HandleFocOpen(string[] tok)
    {
        int vqMv = ParseI(tok[1]), erpm = ParseI(tok[2]), dir = ParseI(tok[3]);
        if (Mode == EscMode.Fault || dir is not (0 or 1))
        {
            return EscProtocol.WrapFrame("ERR,FOC_OPEN_REJECT");
        }
        if (vqMv <= 0)
        {
            ClearOutputs();
            Mode = EscMode.Idle;
            return EscProtocol.WrapFrame("OK,FOC_OPEN");
        }
        if (vqMv > 4000 || erpm < 60 || erpm > 30000 || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_OPEN_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focState = FocState.OpenVq;
        _focSensor = FocSensorMode.OpenLoop;
        _focDir = dir;
        _focOpenVqV = vqMv * 0.001;
        _focOpenErpm = erpm;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_OPEN");
    }

    private string HandleFocIq(string[] tok)
    {
        int iqMa = ParseI(tok[1]), smRaw = ParseI(tok[2]);
        if (Mode == EscMode.Fault || smRaw is not (1 or 2 or 3 or 4))
        {
            return EscProtocol.WrapFrame("ERR,FOC_IQ_REJECT");
        }
        var sensor = (FocSensorMode)smRaw;
        if (Math.Abs(iqMa) < 10)
        {
            ClearOutputs();
            Mode = EscMode.Idle;
            return EscProtocol.WrapFrame("OK,FOC_IQ");
        }
        if (Math.Abs(iqMa) > _focIqMaxMa || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_IQ_REJECT");
        }
        if (sensor == FocSensorMode.Mt6701 && !_encPresent)
        {
            return EscProtocol.WrapFrame("ERR,FOC_IQ_REJECT");
        }
        double iqA = iqMa * 0.001;
        int newDir = iqA < 0 ? 1 : 0;
        bool isSl = sensor != FocSensorMode.Mt6701;
        if (Mode != EscMode.Foc || _focState is FocState.Idle or FocState.Chime)
        {
            ClearOutputs();
            Mode = EscMode.Foc;
            _focSensor = sensor;
            _focDir = newDir;
            _focIqRefA = iqA;
            _focTargetMode = FocState.ClosedIq;
            _focState = sensor == FocSensorMode.Mt6701
                ? FocState.ClosedIq
                : (_focFlyEn != 0 ? FocState.FlyingStart : FocState.Align);
        }
        else
        {
            if (_focState is FocState.OpenVq or FocState.IdentRs or FocState.IdentFlux or FocState.AlignEnc or FocState.CalCogging or FocState.IdSquare ||
                _focSensor != sensor || (isSl && newDir != _focDir))
            {
                return EscProtocol.WrapFrame("ERR,FOC_IQ_REJECT");
            }
            _focDir = newDir;
            _focIqRefA = iqA;
            _focTargetMode = FocState.ClosedIq;
            _focState = FocState.ClosedIq;
            _trajActive = false;
        }
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_IQ");
    }

    private string HandleFocRpm(string[] tok)
    {
        int rpm = ParseI(tok[1]), dir = ParseI(tok[2]), smRaw = ParseI(tok[3]);
        if (Mode == EscMode.Fault || dir is not (0 or 1) || smRaw is not (1 or 2 or 3 or 4))
        {
            return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
        }
        var sensor = (FocSensorMode)smRaw;
        if (rpm == 0)
        {
            ClearOutputs();
            Mode = EscMode.Idle;
            return EscProtocol.WrapFrame("OK,FOC_RPM");
        }
        int minRpm = sensor == FocSensorMode.Mt6701 ? 1 : 300;
        if (rpm < minRpm || rpm > 14000 || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
        }
        if (sensor == FocSensorMode.Mt6701 && !_encPresent)
        {
            return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
        }
        bool isSl = sensor != FocSensorMode.Mt6701;
        if (Mode != EscMode.Foc || _focState is FocState.Idle or FocState.Chime)
        {
            ClearOutputs();
            Mode = EscMode.Foc;
            _focDir = dir;
            _focSensor = sensor;
            _focTargetRpm = rpm;
            _focTargetMode = FocState.ClosedRpm;
            _focState = sensor == FocSensorMode.Mt6701
                ? FocState.ClosedRpm
                : (_focFlyEn != 0 ? FocState.FlyingStart : FocState.Align);
        }
        else
        {
            if (_focState is FocState.OpenVq or FocState.IdentRs or FocState.IdentFlux or FocState.AlignEnc or FocState.CalCogging or FocState.IdSquare ||
                _focSensor != sensor || (isSl && dir != _focDir))
            {
                return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
            }
            _focDir = dir;
            _focTargetRpm = rpm;
            _focTargetMode = FocState.ClosedRpm;
            _focState = FocState.ClosedRpm;
            _trajActive = false;
        }
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_RPM");
    }

    private string HandleFocPos(string[] tok)
    {
        int targetMdeg = ParseI(tok[1]);
        if (Mode == EscMode.Fault || !_encPresent || !_encCalibrated ||
            targetMdeg < -360_000_000 || targetMdeg > 360_000_000 || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_POS_REJECT");
        }
        double targetRad = targetMdeg * (Math.PI / 180000.0);
        if (Mode != EscMode.Foc || _focState is FocState.Idle or FocState.Chime)
        {
            ClearOutputs();
            Mode = EscMode.Foc;
            _focSensor = FocSensorMode.Mt6701;
            _focState = FocState.ClosedPos;
        }
        else if (_focSensor != FocSensorMode.Mt6701 ||
                 _focState is not (FocState.ClosedPos or FocState.ClosedRpm or FocState.ClosedIq))
        {
            return EscProtocol.WrapFrame("ERR,FOC_POS_REJECT");
        }
        else
        {
            _focState = FocState.ClosedPos;
        }
        _posTargetRad = targetRad;
        _trajActive = false;
        _trajType = TrajectoryType.Step;
        _trajVelRefRpm = 0.0;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_POS");
    }

    private string HandleFocPosZero()
    {
        if (Mode == EscMode.Fault)
        {
            return EscProtocol.WrapFrame("ERR,FOC_POS_ZERO_REJECT");
        }
        _posMechRad = 0.0;
        if (_focState is FocState.ClosedPos or FocState.Step6Pos)
        {
            _posTargetRad = 0.0;
            _trajActive = false;
            _trajVelRefRpm = 0.0;
        }
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_POS_ZERO");
    }

    private string HandleFocHomeSet()
    {
        if (Mode == EscMode.Fault || !_encPresent ||
            (_focState is not (FocState.Idle or FocState.ClosedPos or FocState.Step6Pos)))
        {
            return EscProtocol.WrapFrame("ERR,FOC_HOME_REJECT");
        }
        _homeZeroRad = Wrap2Pi(_homeZeroRad + _posMechRad);
        _homeCalibrated = true;
        _posMechRad = 0.0;
        _posTargetRad = 0.0;
        _trajActive = false;
        int homeMdeg = (int)Math.Round(Wrap2Pi(_homeZeroRad) * (180000.0 / Math.PI));
        TouchHeartbeat();
        return EscProtocol.WrapFrame(string.Create(CultureInfo.InvariantCulture, $"OK,FOC_HOME_SET,{homeMdeg}"));
    }

    private string HandleFocHomeInfo()
    {
        int homeMdeg = (int)Math.Round(Wrap2Pi(_homeZeroRad) * (180000.0 / Math.PI));
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,HOME_INFO,{(_homeCalibrated ? 1 : 0)},{homeMdeg},{_bootSongId}"));
    }

    private string HandleFocPosCfg(string[] tok)
    {
        int kp = ParseI(tok[1]), ki = ParseI(tok[2]), kd = ParseI(tok[3]), maxRpm = ParseI(tok[4]);
        if (kp < 0 || kp > 50000 || ki < 0 || ki > 50000 || kd < 0 || kd > 1000 || maxRpm < 100 || maxRpm > 6000)
        {
            return EscProtocol.WrapFrame("ERR,FOC_POS_CFG_RANGE");
        }
        _posKpMrpmDeg = kp;
        _posKiMrpmDegs = ki;
        _posKdMilli = kd;
        _posMaxRpm = maxRpm;
        return EscProtocol.WrapFrame("OK,FOC_POS_CFG");
    }

    private string HandleFocPosInfo()
    {
        int posM = (int)Math.Round(_posMechRad * (180000.0 / Math.PI));
        int tgtM = (int)Math.Round(_posTargetRad * (180000.0 / Math.PI));
        int errM = tgtM - posM;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,POS_INFO,{posM},{tgtM},{errM},{_posKpMrpmDeg},{_posKiMrpmDegs},{_posKdMilli},{_posMaxRpm}"));
    }

    private string HandleTraj(string[] tok, bool useStep6)
    {
        string errTag = useStep6 ? "ERR,STEP6_TRAJ_REJECT" : "ERR,FOC_TRAJ_REJECT";
        string okTag = useStep6 ? "OK,STEP6_TRAJ" : "OK,FOC_TRAJ";
        int typeRaw = ParseI(tok[1]), ampMdeg = ParseI(tok[2]), paramU = ParseI(tok[3]), ffPct = ParseI(tok[4]);
        if (Mode == EscMode.Fault || !_encPresent || !_encCalibrated ||
            typeRaw < 0 || typeRaw > 2 || ffPct < 0 || ffPct > 100 ||
            ampMdeg < -36_000_000 || ampMdeg > 36_000_000 || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame(errTag);
        }
        double paramF = typeRaw == 2 ? paramU * 0.001 : paramU;
        if (typeRaw == 1 && (paramF < 30.0 || paramF > _posMaxRpm))
        {
            return EscProtocol.WrapFrame(errTag);
        }
        if (typeRaw == 2 && (paramF < 0.10 || paramF > 3.0))
        {
            return EscProtocol.WrapFrame(errTag);
        }
        FocState targetState = useStep6 ? FocState.Step6Pos : FocState.ClosedPos;
        if (Mode != EscMode.Foc || _focState != targetState)
        {
            ClearOutputs();
            Mode = EscMode.Foc;
            _focSensor = FocSensorMode.Mt6701;
            _focState = targetState;
        }
        _trajType = (TrajectoryType)typeRaw;
        _trajActive = typeRaw != 0 || useStep6;
        _trajStartRad = _posMechRad;
        _trajAmpRad = ampMdeg * (Math.PI / 180000.0);
        _trajParam = paramF;
        // v3.9.1: classic Voltage-Mode 6-Step ignores FF gain (pure Pos P -> Speed PI -> duty)
        _trajFfGain = useStep6 ? 0.0 : ffPct * 0.01;
        _trajElapsedS = 0.0;
        _trajVelRefRpm = 0.0;
        _step6DutyInt = 0.0;
        _posTargetRad = typeRaw == 0 ? _trajAmpRad : _posMechRad;
        TouchHeartbeat();
        return EscProtocol.WrapFrame(okTag);
    }

    private string HandleCalCogging()
    {
        if (Mode != EscMode.Idle || !_encPresent || !_encCalibrated || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_CAL_COGGING_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focSensor = FocSensorMode.Mt6701;
        _focState = FocState.CalCogging;
        _cogValid = false;
        _cogEnabled = false;
        _cogProgressPct = 0;
        _cogPeakMa = 0;
        _cogRmsMa = 0;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_CAL_COGGING");
    }

    private string HandleCogEn(string[] tok)
    {
        int en = ParseI(tok[1]);
        if (en is not (0 or 1))
        {
            return EscProtocol.WrapFrame("ERR,FOC_COG_EN_PARAM");
        }
        if (en == 1 && !_cogValid)
        {
            return EscProtocol.WrapFrame("ERR,FOC_COG_NOT_CAL");
        }
        _cogEnabled = en != 0;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,FOC_COG_EN,{(_cogEnabled ? 1 : 0)},{(_cogValid ? 1 : 0)}"));
    }

    private string HandleCogInfo()
        => EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,COG_INFO,{(_cogValid ? 1 : 0)},{(_cogEnabled ? 1 : 0)},{_cogPeakMa},{_cogRmsMa},{_cogProgressPct}"));

    private string HandleCogGet(string[] tok)
    {
        int st = ParseI(tok[1]);
        if (st < 0 || st > EscProtocol.CoggingBinCount - 8)
        {
            return EscProtocol.WrapFrame("ERR,FOC_COG_GET_RANGE");
        }
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,COG_BIN,{st},{_cogLutMa[st]},{_cogLutMa[st + 1]},{_cogLutMa[st + 2]},{_cogLutMa[st + 3]}," +
            $"{_cogLutMa[st + 4]},{_cogLutMa[st + 5]},{_cogLutMa[st + 6]},{_cogLutMa[st + 7]}"));
    }

    private string HandleIdSq(string[] tok)
    {
        int ampMa = ParseI(tok[1]), freqHz = ParseI(tok[2]);
        if (Mode != EscMode.Idle || ampMa < 100 || ampMa > 4000 || freqHz < 5 || freqHz > 500 || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_ID_SQ_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focState = FocState.IdSquare;
        _focSensor = _encCalibrated ? FocSensorMode.Mt6701 : FocSensorMode.OpenLoop;
        _idSqAmpA = ampMa * 0.001;
        _idSqFreqHz = freqHz;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_ID_SQ");
    }

    private string HandleChime(string[] tok)
    {
        int sid = tok.Length == 2 ? ParseI(tok[1]) : 1;
        if (sid < 0 || sid >= ChimeDurationsMs.Length || Mode != EscMode.Idle || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_CHIME_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focState = FocState.Chime;
        _activeChimeSong = sid;
        _lastHbMs = TMs;
        return EscProtocol.WrapFrame(string.Create(CultureInfo.InvariantCulture, $"OK,FOC_CHIME,{sid}"));
    }

    private string HandleBootSong(string[] tok)
    {
        int sid = ParseI(tok[1]);
        if (sid < -1 || sid >= ChimeDurationsMs.Length)
        {
            return EscProtocol.WrapFrame("ERR,FOC_BOOTSONG_PARAM");
        }
        _bootSongId = sid;
        return EscProtocol.WrapFrame(string.Create(CultureInfo.InvariantCulture, $"OK,FOC_BOOTSONG,{sid}"));
    }

    private string HandleIdentRs()
    {
        if (Mode != EscMode.Idle || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_IDENT_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focState = FocState.IdentRs;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_IDENT");
    }

    private string HandleIdentFlux()
    {
        if (Mode != EscMode.Idle || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_IDENT_FLUX_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focState = FocState.IdentFlux;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_IDENT_FLUX");
    }

    private string HandleAlignEnc()
    {
        if (Mode != EscMode.Idle || !_encPresent || CheckFaults(true) != 0)
        {
            return EscProtocol.WrapFrame("ERR,FOC_ALIGN_REJECT");
        }
        ClearOutputs();
        Mode = EscMode.Foc;
        _focSensor = FocSensorMode.Mt6701;
        _focState = FocState.AlignEnc;
        TouchHeartbeat();
        return EscProtocol.WrapFrame("OK,FOC_ALIGN");
    }

    private string HandleGetId()
    {
        int flags = (_focIdentDone ? 1 : 0) | (_focIdentLsDone ? 2 : 0) | (_focIdentFluxDone ? 4 : 0);
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,FOC_ID,{_focRsMohm},{_focLsUh},{_focFluxUwb},{_focObsDtPm},{flags:X2}"));
    }

    private string HandleEncInfo()
    {
        double mech = Wrap2Pi(_posMechRad + _homeZeroRad + _encZeroRad);
        int raw14 = (int)Math.Round(mech * 16384.0 / (2.0 * Math.PI)) & 0x3FFF;
        int mdeg = (int)Math.Round(mech * (180000.0 / Math.PI));
        int zeroMdeg = (int)Math.Round(Wrap2Pi(_encZeroRad) * (180000.0 / Math.PI));
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,ENC_INFO,{(_encPresent ? 1 : 0)},{raw14},{mdeg},{(_encCalibrated ? 1 : 0)},{zeroMdeg},{_encDir}"));
    }

    private string HandleFocCfg(string[] tok)
    {
        if (_focState != FocState.Idle)
        {
            return EscProtocol.WrapFrame("ERR,FOC_CFG_BUSY");
        }
        int pp = ParseI(tok[1]), rsM = ParseI(tok[2]), lsU = ParseI(tok[3]), flU = ParseI(tok[4]);
        int bw = ParseI(tok[5]), iqM = ParseI(tok[6]), obw = ParseI(tok[7]);
        if (pp < 1 || pp > 24 || rsM < 10 || rsM > 20000 || lsU < 3 || lsU > 50000 ||
            flU < 50 || flU > 200000 || bw < 50 || bw > 2000 || iqM < 500 || iqM > 15000 || obw < 100 || obw > 10000)
        {
            return EscProtocol.WrapFrame("ERR,FOC_CFG_RANGE");
        }
        _focPolePairs = pp;
        _focRsMohm = rsM;
        _focLsUh = lsU;
        _focFluxUwb = flU;
        _focCurrBwHz = bw;
        _focIqMaxMa = iqM;
        _focObsBwRads = obw;
        return EscProtocol.WrapFrame("OK,FOC_CFG");
    }

    private string HandleFocPi(string[] tok)
    {
        int kp = ParseI(tok[1]), ki = ParseI(tok[2]);
        if (kp < 0 || kp > 500000 || ki < 0 || ki > 5000000)
        {
            return EscProtocol.WrapFrame("ERR,FOC_PI_RANGE");
        }
        _focSpdKpUa = kp;
        _focSpdKiUa = ki;
        return EscProtocol.WrapFrame("OK,FOC_PI");
    }

    private string HandleFocAdv(string[] tok)
    {
        int slew = ParseI(tok[1]), fw = ParseI(tok[2]), rs = ParseI(tok[3]), rm = ParseI(tok[4]), fly = ParseI(tok[5]);
        if (slew < 0 || slew > 50000 || fw < 0 || fw > 6000 || fw > (int)(0.85 * _focIqMaxMa) ||
            rs < 10000 || rm <= rs + 100 || rm > 18000 || fly is not (0 or 1))
        {
            return EscProtocol.WrapFrame("ERR,FOC_ADV_RANGE");
        }
        _focSlewRpmS = slew;
        _focFwMaxMa = fw;
        _focRegenStartMv = rs;
        _focRegenMaxMv = rm;
        _focFlyEn = fly;
        return EscProtocol.WrapFrame("OK,FOC_ADV");
    }

    private string HandleFocV4(string[] tok)
    {
        int dob = ParseI(tok[1]), j = ParseI(tok[2]), mod = ParseI(tok[3]);
        if (dob < 0 || dob > 100 || j < 1 || j > 500000 || mod < 700 || mod > 1050)
        {
            return EscProtocol.WrapFrame("ERR,FOC_V4_RANGE");
        }
        _focDobBwHz = dob;
        _focJ0p1Ukgm2 = j;
        _focModMaxPm = mod;
        return EscProtocol.WrapFrame("OK,FOC_V4");
    }

    private string HandleFocV5(string[] tok)
    {
        int dt = ParseI(tok[1]), kr = ParseI(tok[2]), dc = ParseI(tok[3]);
        if (dt < 0 || dt > 40 || kr < 0 || kr > 2000 || dc is not (0 or 1))
        {
            return EscProtocol.WrapFrame("ERR,FOC_V5_RANGE");
        }
        _focDeadtimePm = dt;
        _focH6KrMohm = kr;
        _focDelayCompEn = dc;
        return EscProtocol.WrapFrame("OK,FOC_V5");
    }

    private string HandlePerf(string[] tok)
    {
        int arg = tok.Length == 2 ? ParseI(tok[1]) : 1;
        if (arg < 0 || arg > 5)
        {
            return EscProtocol.WrapFrame("ERR,FOC_PERF_PARAM");
        }
        if (arg == 0)
        {
            _isrMax0p1Us = _isrLast0p1Us;
            _isrOverruns = 0;
        }
        else if (arg >= 2)
        {
            if (Mode != EscMode.Idle || _focState != FocState.Idle)
            {
                return EscProtocol.WrapFrame("ERR,FOC_PERF_BUSY");
            }
            return arg switch
            {
                2 => EscProtocol.WrapFrame("OK,FOC_PERF,287,349,0,1794"),
                3 => EscProtocol.WrapFrame("OK,FOC_PERF,234,271,0,1794"),
                4 => EscProtocol.WrapFrame("OK,FOC_PERF,248,292,0,1794"),
                _ => EscProtocol.WrapFrame("OK,FOC_PERF,54,48,229,18"),
            };
        }
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,FOC_PERF,{_isrLast0p1Us},{_isrMax0p1Us},{_isrOverruns},{_dmaRateHz}"));
    }

    private string HandleScopeCap(string[] tok)
    {
        int decim = ParseI(tok[1]), trig = ParseI(tok[2]);
        int avg = tok.Length == 4 ? ParseI(tok[3]) : 1;
        if (decim < 1 || decim > 16 || trig < 0 || trig > 2 || avg is not (1 or 2 or 4 or 8))
        {
            return EscProtocol.WrapFrame("ERR,FOC_CAP_PARAM");
        }
        if (avg > 1 && trig != 1)
        {
            return EscProtocol.WrapFrame("ERR,FOC_CAP_PARAM");
        }
        PopulateScopeCapture(decim, trig, avg);
        return EscProtocol.WrapFrame("OK,FOC_CAP");
    }

    private string HandleScopeStat()
    {
        int fsHz = 16000 / Math.Max(1, _scopeDecim);
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,CAP_STAT,{_scopeState},{_scopeSamples.Count},{_scopeDecim},{fsHz},{_scopeAvg}"));
    }

    private string HandleScopeGet(string[] tok)
    {
        int idx = ParseI(tok[1]);
        if (idx < 0 || idx >= EscProtocol.ScopeLen)
        {
            return EscProtocol.WrapFrame("ERR,CAP_GET_IDX");
        }
        if (_scopeState != 3 || idx >= _scopeSamples.Count)
        {
            return EscProtocol.WrapFrame("ERR,CAP_NOT_READY");
        }
        ScopeSample s = _scopeSamples[idx];
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"OK,CAP,{idx},{s.IuMa},{s.IvMa},{s.IwMa},{s.IdMa},{s.IqMa},{s.VdMv},{s.VqMv},{s.ThetaCdeg},{s.VbusMv},{s.Rpm}"));
    }

    private string HandleScopeDump()
    {
        if (_scopeState != 3 || _scopeSamples.Count == 0)
        {
            return EscProtocol.WrapFrame("ERR,CAP_NOT_READY");
        }
        _pendingLines.Clear();
        foreach (ScopeSample s in _scopeSamples)
        {
            _pendingLines.Add(EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"CAP,{s.Idx},{s.IuMa},{s.IvMa},{s.IwMa},{s.IdMa},{s.IqMa},{s.VdMv},{s.VqMv},{s.ThetaCdeg},{s.VbusMv},{s.Rpm}")));
        }
        _pendingLines.Add(EscProtocol.WrapFrame($"OK,CAP_DONE,{_scopeSamples.Count}"));
        return EscProtocol.WrapFrame($"OK,CAP_DUMP,{_scopeSamples.Count}");
    }

    private string HandleNvmSave()
    {
        if (Mode != EscMode.Idle || _focState != FocState.Idle)
        {
            return EscProtocol.WrapFrame("ERR,NVM_BUSY");
        }
        _nvmSeq++;
        _nvmSlot = (_nvmSeq - 1) % 1024;
        _savedNvm = new NvmSlot(
            _nvmSeq, _nvmSlot, Calibrated, [.. _calZeroMv],
            _focRsMohm, _focLsUh, _focFluxUwb, _focObsDtPm,
            _focIdentDone, _focIdentLsDone, _focIdentFluxDone,
            _encCalibrated, _encZeroRad, _encDir,
            _homeCalibrated, _homeZeroRad, _bootSongId,
            _posKpMrpmDeg, _posKiMrpmDegs, _posKdMilli, _posMaxRpm,
            _imaxMa, _vminMv, _vmaxMv, _maxDutyPm);
        return EscProtocol.WrapFrame(string.Create(CultureInfo.InvariantCulture, $"OK,FOC_SAVE,{_nvmSeq},{_nvmSlot}"));
    }

    private string HandleNvmLoad()
    {
        if (Mode != EscMode.Idle || _focState != FocState.Idle)
        {
            return EscProtocol.WrapFrame("ERR,NVM_BUSY");
        }
        if (_savedNvm is null)
        {
            return EscProtocol.WrapFrame("ERR,NVM_EMPTY");
        }
        Calibrated = _savedNvm.Calibrated;
        Array.Copy(_savedNvm.CalZeroMv, _calZeroMv, 4);
        _focRsMohm = _savedNvm.RsMohm;
        _focLsUh = _savedNvm.LsUh;
        _focFluxUwb = _savedNvm.FluxUwb;
        _focObsDtPm = _savedNvm.ObsDtPm;
        _focIdentDone = _savedNvm.IdentDone;
        _focIdentLsDone = _savedNvm.IdentLsDone;
        _focIdentFluxDone = _savedNvm.IdentFluxDone;
        _encCalibrated = _savedNvm.EncCal;
        _encZeroRad = _savedNvm.EncZeroRad;
        _encDir = _savedNvm.EncDir;
        _homeCalibrated = _savedNvm.HomeCal;
        _homeZeroRad = _savedNvm.HomeZeroRad;
        _bootSongId = _savedNvm.BootSongId;
        _posKpMrpmDeg = _savedNvm.PosKpMrpmDeg;
        _posKiMrpmDegs = _savedNvm.PosKiMrpmDegs;
        _posKdMilli = _savedNvm.PosKdMilli;
        _posMaxRpm = _savedNvm.PosMaxRpm;
        _imaxMa = _savedNvm.ImaxMa;
        _vminMv = _savedNvm.VminMv;
        _vmaxMv = _savedNvm.VmaxMv;
        _maxDutyPm = _savedNvm.MaxDutyPm;
        return EscProtocol.WrapFrame(string.Create(CultureInfo.InvariantCulture, $"OK,FOC_LOAD,{_savedNvm.Seq},{_savedNvm.Slot}"));
    }

    private string HandleNvmReset()
    {
        if (Mode != EscMode.Idle || _focState != FocState.Idle)
        {
            return EscProtocol.WrapFrame("ERR,NVM_BUSY");
        }
        _savedNvm = null;
        _focRsMohm = OptimizedPresets.FocDefaultRsMohm;
        _focLsUh = OptimizedPresets.FocDefaultLsUh;
        _focFluxUwb = OptimizedPresets.FocDefaultFluxUwb;
        _focCurrBwHz = OptimizedPresets.FocCurrBwHz;
        _focIdentDone = false;
        _focIdentLsDone = false;
        _focIdentFluxDone = false;
        _encCalibrated = false;
        _homeCalibrated = false;
        _homeZeroRad = 0.0;
        _bootSongId = 1;
        _posKpMrpmDeg = OptimizedPresets.PosKpMrpmDeg;
        _posKiMrpmDegs = OptimizedPresets.PosKiMrpmDegs;
        _posKdMilli = OptimizedPresets.PosKdMilli;
        _posMaxRpm = OptimizedPresets.PosMaxRpm;
        Calibrated = false;
        return EscProtocol.WrapFrame("OK,FOC_NVM_RESET");
    }

    private void PopulateScopeCapture(int decim, int trig, int avg)
    {
        _scopeDecim = decim;
        _scopeTrig = trig;
        _scopeAvg = avg;
        double fs = 16000.0 / decim;
        double dt = 1.0 / fs;
        int vbusMv = (int)Math.Round(VBusV * 1000.0);
        _scopeSamples.Clear();

        if (_focState == FocState.IdSquare)
        {
            // Synthetic 16 kHz d-axis step response matching real COM23 v3.9 (t_r ~= 1.31 ms, 0% overshoot)
            double tau = 1.0 / (2.0 * Math.PI * Math.Max(80.0, _focCurrBwHz) * 0.76);
            double period = 1.0 / Math.Max(5.0, _idSqFreqHz);
            double rs = _focRsMohm * 0.001;
            double sigma = NoiseLsb > 0.0 ? 0.012 : 0.0;
            double idState = 0.0;
            double alpha = 1.0 - Math.Exp(-dt / tau);
            for (int k = 0; k < EscProtocol.ScopeLen; k++)
            {
                double t = k * dt;
                double cyc = (t + 0.0005) % period;
                bool hi = k >= 16 && cyc < period * 0.5;
                double idRef = hi ? _idSqAmpA : 0.0;
                idState += (idRef - idState) * alpha;
                double idMeas = idState + NextGaussian(0.0, sigma);
                double iqMeas = NextGaussian(0.0, sigma * 0.7);
                double vd = idRef * rs + (idRef - idState) * 1.15;
                _scopeSamples.Add(new ScopeSample(
                    k,
                    (int)Math.Round(idMeas * 1000.0),
                    (int)Math.Round(-0.5 * idMeas * 1000.0),
                    (int)Math.Round(-0.5 * idMeas * 1000.0),
                    (int)Math.Round(idMeas * 1000.0),
                    (int)Math.Round(iqMeas * 1000.0),
                    (int)Math.Round(vd * 1000.0),
                    0,
                    0,
                    vbusMv,
                    (int)Math.Round(idRef * 1000.0)));
            }
            _scopeState = 3;
            return;
        }

        int pp = Math.Max(1, _focPolePairs);
        double rpm = Math.Abs(_focRpmF) > 50.0 ? _focRpmF : 2800.0;
        double iqA = Math.Abs(_focIqA) > 0.05 ? _focIqA : 1.2;
        double idA = _focIdA;
        int vdMv = (int)Math.Round(_focVdV * 1000.0);
        int vqMv = (int)Math.Round((Math.Abs(_focVqV) > 0.1 ? _focVqV : 2.1) * 1000.0);
        double we = rpm * pp * (2.0 * Math.PI / 60.0);
        double th = trig == 1 ? 0.0 : _focThetaRad;
        double ovmH5 = _focModMaxPm > 950 ? 0.14
            : _focH6KrMohm >= 300 ? 0.022
            : _focDeadtimePm > 0 ? 0.075
            : 0.13;
        double noiseSigma = NoiseLsb > 0.0 ? 0.028 / Math.Sqrt(Math.Max(1, avg)) : 0.0;

        for (int k = 0; k < EscProtocol.ScopeLen; k++)
        {
            double ang = Wrap2Pi(th + we * (k * dt));
            double c = Math.Cos(ang);
            double s = Math.Sin(ang);
            double ia = idA * c - iqA * s + ovmH5 * iqA * Math.Sin(5.0 * ang) + NextGaussian(0.0, noiseSigma);
            double ib = idA * s + iqA * c - ovmH5 * iqA * Math.Cos(5.0 * ang) + NextGaussian(0.0, noiseSigma);
            double iu = ia;
            double iv = -0.5 * ia + 0.8660254 * ib;
            double iw = -0.5 * ia - 0.8660254 * ib;
            int thCdeg = (int)Math.Round(ang * (18000.0 / Math.PI)) % 36000;
            _scopeSamples.Add(new ScopeSample(
                k,
                (int)Math.Round(iu * 1000.0),
                (int)Math.Round(iv * 1000.0),
                (int)Math.Round(iw * 1000.0),
                (int)Math.Round(idA * 1000.0),
                (int)Math.Round(iqA * 1000.0),
                vdMv,
                vqMv,
                thCdeg,
                vbusMv,
                (int)Math.Round(rpm)));
        }
        _scopeState = 3;
    }

    private void StepFoc(int dtMs)
    {
        double dtS = dtMs * 0.001;
        _focElapsedMs += dtMs;
        int pp = Math.Max(1, _focPolePairs);
        double rs = _focRsMohm * 0.001;
        double flux = _focFluxUwb * 1e-6;
        double iqMax = Math.Min(_focIqMaxMa * 0.001, Math.Max(0.5, (_imaxMa - 100) * 0.001));
        double sign = _focDir != 0 ? -1.0 : 1.0;

        switch (_focState)
        {
            case FocState.OpenVq:
            {
                double ramp = Math.Min(1.0, _focElapsedMs / 300.0);
                _focRpmF = sign * (_focOpenErpm / pp) * (0.2 + 0.8 * ramp);
                _focIdA = 0.15;
                _focIqA = sign * (_focOpenVqV / Math.Max(rs + 0.25, 0.35)) * 0.45;
                _focIqRefA = _focIqA;
                _focVdV = 0.0;
                _focVqV = sign * _focOpenVqV;
                break;
            }
            case FocState.IdentRs:
                _focIdA = 1.5;
                _focIqA = 0.0;
                _focIqRefA = 0.0;
                _focVdV = 1.5 * rs;
                _focVqV = 0.0;
                _focRpmF = 0.0;
                if (_focElapsedMs >= 350)
                {
                    _focIdentDone = true;
                    _focIdentLsDone = true;
                    FinishSelfTerminatingFoc();
                    return;
                }
                break;

            case FocState.IdentFlux:
                _focIdA = 0.0;
                _focIqA = 1.5;
                _focIqRefA = 1.5;
                _focRpmF = 1500.0 * Math.Min(1.0, _focElapsedMs / 300.0);
                _focVdV = 0.0;
                _focVqV = 1.5 * rs + flux * (_focRpmF * pp * (2.0 * Math.PI / 60.0));
                if (_focElapsedMs >= 500)
                {
                    _focIdentFluxDone = true;
                    FinishSelfTerminatingFoc();
                    return;
                }
                break;

            case FocState.AlignEnc:
                _focIdA = 1.5;
                _focIqA = 0.0;
                _focVdV = 1.5 * rs;
                _focVqV = 0.0;
                _focRpmF = 0.0;
                if (_focElapsedMs >= 400)
                {
                    _encCalibrated = true;
                    _encDir = 1;
                    FinishSelfTerminatingFoc();
                    return;
                }
                break;

            case FocState.CalCogging:
            {
                const double totalMs = 8750.0;
                double pct = Math.Min(99.0, _focElapsedMs * 99.0 / totalMs);
                _cogProgressPct = (int)pct;
                bool reversePass = _focElapsedMs >= 4500;
                _focRpmF = reversePass ? -15.0 : 15.0;
                _posMechRad += _focRpmF * (2.0 * Math.PI / 60.0) * dtS;
                _focIqA = 0.25 * (reversePass ? -1.0 : 1.0) + 0.15 * Math.Sin(14.0 * _posMechRad);
                _focIqRefA = _focIqA;
                _focIdA = 0.0;
                _focVdV = 0.0;
                _focVqV = _focIqA * rs;
                if (_focElapsedMs >= totalMs)
                {
                    PopulateLearnedCoggingLut();
                    FinishSelfTerminatingFoc();
                    return;
                }
                break;
            }

            case FocState.Chime:
            {
                int dur = ChimeDurationsMs[Math.Clamp(_activeChimeSong, 0, ChimeDurationsMs.Length - 1)];
                _focIdA = 0.22;
                _focIqA = 0.12 * Math.Sin(_focElapsedMs * 0.08);
                _focVdV = 0.25;
                _focVqV = 0.15;
                _focRpmF = 0.0;
                if (_focElapsedMs >= dur)
                {
                    FinishSelfTerminatingFoc();
                    return;
                }
                break;
            }

            case FocState.IdSquare:
            {
                double period = 1.0 / Math.Max(5.0, _idSqFreqHz);
                bool hi = ((_focElapsedMs * 0.001) % period) < period * 0.5;
                _focIdA = hi ? _idSqAmpA : 0.0;
                _focIqA = 0.0;
                _focIqRefA = 0.0;
                _focVdV = _focIdA * rs;
                _focVqV = 0.0;
                _focRpmF = 0.0;
                break;
            }

            case FocState.FlyingStart:
                _focIdA = 0.0;
                _focIqA = 0.0;
                _focVdV = 0.0;
                _focVqV = 0.0;
                if (_focElapsedMs >= 35)
                {
                    _focState = FocState.Align;
                    _focElapsedMs = 0;
                }
                break;

            case FocState.Align:
                _focIdA = 1.2;
                _focIqA = 0.0;
                _focVdV = 1.2 * rs;
                _focVqV = 0.0;
                _focRpmF = 0.0;
                _focObsLocked = false;
                if (_focElapsedMs >= 180)
                {
                    _focState = FocState.IfRamp;
                    _focElapsedMs = 0;
                }
                break;

            case FocState.IfRamp:
            {
                double frac = Math.Min(1.0, _focElapsedMs / 350.0);
                _focIdA = 0.25 * (1.0 - frac);
                _focIqA = 1.2 * sign;
                _focRpmF = (200.0 + 1300.0 * frac) * sign;
                double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
                _focVdV = _focIdA * rs;
                _focVqV = _focIqA * rs + flux * we;
                if (frac >= 1.0)
                {
                    _focObsLocked = true;
                    _focState = _focTargetMode;
                    _focSpdInt = 0.35 * sign;
                }
                break;
            }

            case FocState.ClosedIq:
            {
                _focObsLocked = true;
                _focIdA = 0.0;
                _focIqA += (_focIqRefA - _focIqA) * Math.Min(1.0, dtS * 40.0);
                double loadScale = Load == LoadPreset.A2212HeavyProp ? 0.6 : 1.0;
                double tgtRpm = Math.Clamp(_focIqA * 2800.0 * loadScale, -6000.0, 6000.0);
                _focRpmF += (tgtRpm - _focRpmF) * Math.Min(1.0, dtS * 6.0);
                double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
                _focVdV = 0.0;
                _focVqV = _focIqA * rs + flux * we;
                break;
            }

            case FocState.ClosedRpm:
            {
                _focObsLocked = true;
                double refRpm = _focTargetRpm * sign;
                double err = refRpm - _focRpmF;
                double kp = _focSpdKpUa * 1e-6;
                double ki = _focSpdKiUa * 1e-6;
                _focSpdInt = Math.Clamp(_focSpdInt + err * ki * dtS, -iqMax, iqMax);
                _focIqRefA = Math.Clamp(_focSpdInt + err * kp, -iqMax, iqMax);
                _focIdA = 0.0;
                _focIqA += (_focIqRefA - _focIqA) * Math.Min(1.0, dtS * 50.0);
                double steadyRpm = (_focIqA - 0.10 * sign) * 6500.0;
                _focRpmF += (steadyRpm - _focRpmF) * Math.Min(1.0, dtS * 7.5);
                double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
                _focVdV = 0.0;
                _focVqV = _focIqA * rs + flux * we;
                break;
            }

            case FocState.ClosedPos:
            case FocState.Step6Pos:
                StepPositionOrTrajectory(dtS, rs, flux, iqMax, pp, isStep6: _focState == FocState.Step6Pos);
                return;
        }

        double omegaMech = _focRpmF * (2.0 * Math.PI / 60.0);
        _posMechRad += omegaMech * dtS;
        _focThetaRad = Wrap2Pi(_posMechRad * pp);
    }

    private void StepPositionOrTrajectory(double dtS, double rs, double flux, double iqMax, int pp, bool isStep6)
    {
        if (_trajActive && _trajType != TrajectoryType.Step)
        {
            EvalAnalyticTrajectory(dtS);
        }
        else
        {
            _trajVelRefRpm = 0.0;
        }

        double errDeg = (_posTargetRad - _posMechRad) * (180.0 / Math.PI);
        double kpPos = _posKpMrpmDeg * 0.001;
        double maxRpm = _posMaxRpm;

        if (isStep6)
        {
            // v3.9.1: Pure classic textbook Voltage-Mode 6-Step (MATLAB BLDC_control_PWM):
            //   Pos P -> Discrete Speed PI -> signed duty_cycle -> 6-Step Commutation Logic
            //   No Velocity/Accel FF, no Anti-Cogging LUT, no inner current PI (IqRef = 0).
            const int subSteps = 20;
            double subDt = dtS / subSteps;
            double vBus = Math.Max(VBusV, 6.0);
            double dutyLim = Math.Clamp(1.68 / vBus, 0.05, 0.20);
            const double kpD = 0.00045;
            const double kiD = 0.01500;
            double rLine = 2.0 * rs + 0.20;
            double kt = 1.5 * pp * flux;
            double omegaM = _focRpmF * (2.0 * Math.PI / 60.0);
            double uDuty = 0.0;
            double iLine = 0.0;

            for (int k = 0; k < subSteps; k++)
            {
                double eDegSub = (_posTargetRad - _posMechRad) * (180.0 / Math.PI);
                double velCmd6 = Math.Clamp(kpPos * eDegSub, -maxRpm, maxRpm);
                double spdErr = velCmd6 - _focRpmF;
                double uUnsat = kpD * spdErr + _step6DutyInt;
                uDuty = Math.Clamp(uUnsat, -dutyLim, dutyLim);
                if ((uDuty == uUnsat) || (uDuty >= dutyLim && spdErr < 0.0) || (uDuty <= -dutyLim && spdErr > 0.0))
                {
                    _step6DutyInt = Math.Clamp(_step6DutyInt + kiD * spdErr * subDt, -dutyLim, dutyLim);
                }

                double weSub = omegaM * pp;
                double vLine = uDuty * vBus;
                double eLine = 1.654 * weSub * flux;
                iLine = Math.Clamp((vLine - eLine) / rLine, -10.0, 10.0);

                // Uncompensated 12N14P cogging + 6-step commutation torque ripple
                double tEm = kt * iLine * (0.933 + 0.067 * Math.Cos(6.0 * _focThetaRad));
                double tCog = 0.0024 * Math.Sin(14.0 * _posMechRad) + 0.0010 * Math.Cos(12.0 * _posMechRad);
                double tFric = 0.0010 * Math.Tanh(_focRpmF / 8.0) + 0.000012 * omegaM;
                omegaM += ((tEm - tCog - tFric) / 4.0e-6) * subDt;
                _posMechRad += omegaM * subDt;
                _focRpmF = omegaM * (60.0 / (2.0 * Math.PI));
                _focThetaRad = Wrap2Pi(_posMechRad * pp);
            }

            int esec = (int)Math.Floor(_focThetaRad * (6.0 / (2.0 * Math.PI))) % 6;
            _step6Sector = esec + 1;
            int tqSign = uDuty >= 0.0 ? 1 : -1;
            double thVec = Wrap2Pi(_focThetaRad + tqSign * (Math.PI * 0.5));
            int vsec = (int)Math.Floor(thVec * (6.0 / (2.0 * Math.PI))) % 6;
            _step6HiLoCode = Step6HiPhase[vsec] * 10 + Step6LoPhase[vsec];
            _step6Duty = Math.Abs(uDuty);

            // No inner current PI in classic Voltage-Mode 6-Step -> IqRef = 0, measured Ia/Ib/Ic projected for scope
            _focIqRefA = 0.0;
            _focIqA = iLine * (0.933 + 0.067 * Math.Cos(6.0 * _focThetaRad));
            _focIdA = iLine * 0.25 * Math.Sin(6.0 * _focThetaRad);
            _focVdV = 0.0;
            _focVqV = uDuty * vBus;
            return;
        }

        double velCmd = Math.Clamp(kpPos * errDeg + _trajFfGain * _trajVelRefRpm, -maxRpm, maxRpm);

        // Model authentic 12N14P cogging + FF lag in FOC trajectory mode
        double cogDistRpm = _cogEnabled ? 1.2 : 11.5;
        double cogWave = cogDistRpm * Math.Sin(14.0 * _posMechRad) + (cogDistRpm * 0.5) * Math.Cos(12.0 * _posMechRad);
        double alphaVel = _trajActive
            ? (_trajFfGain > 0.5 ? 42.0 : 12.0)
            : 26.0;

        double targetRpmPhys = velCmd - (Math.Abs(_trajVelRefRpm) > 5.0 ? cogWave * 0.35 : 0.0);
        _focRpmF += (targetRpmPhys - _focRpmF) * Math.Min(1.0, dtS * alphaVel);
        if (!_trajActive && Math.Abs(errDeg) < 0.05 && Math.Abs(_focRpmF) < 2.0)
        {
            _focRpmF *= 0.6;
        }

        double omegaM2 = _focRpmF * (2.0 * Math.PI / 60.0);
        _posMechRad += omegaM2 * dtS;
        _focThetaRad = Wrap2Pi(_posMechRad * pp);

        double iqCmd = Math.Clamp(
            0.0045 * (velCmd - _focRpmF) + 0.14 * Math.Tanh(_focRpmF / 25.0) +
            (_cogEnabled ? 0.015 : 0.085) * Math.Sin(14.0 * _posMechRad),
            -iqMax, iqMax);
        _focIqRefA = iqCmd;
        _focIqA += (iqCmd - _focIqA) * Math.Min(1.0, dtS * 60.0);
        _focIdA = 0.0;
        double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
        _focVdV = _focIdA * rs;
        _focVqV = _focIqA * rs + flux * we;
    }

    private void EvalAnalyticTrajectory(double dtS)
    {
        _trajElapsedS += dtS;
        double t = _trajElapsedS;
        if (_trajType == TrajectoryType.Trapezoid)
        {
            double ampDeg = _trajAmpRad * (180.0 / Math.PI);
            double sgn = ampDeg >= 0.0 ? 1.0 : -1.0;
            double distDeg = Math.Abs(ampDeg);
            double wMax = Math.Clamp(_trajParam, 30.0, _posMaxRpm);
            double vMax = wMax * 6.0;
            double aRpmS = Math.Clamp(10.0 * wMax, 600.0, 3000.0);
            double aDegS2 = aRpmS * 6.0;

            double tAcc, tCruise;
            if (vMax * vMax <= distDeg * aDegS2)
            {
                tAcc = vMax / aDegS2;
                tCruise = (distDeg - vMax * tAcc) / vMax;
            }
            else
            {
                tAcc = Math.Sqrt(distDeg / aDegS2);
                tCruise = 0.0;
                vMax = aDegS2 * tAcc;
            }
            double tLeg = 2.0 * tAcc + tCruise;
            const double tHold = 0.60;

            double posDeg, velDps;
            if (t < tLeg)
            {
                if (t < tAcc)
                {
                    posDeg = 0.5 * aDegS2 * t * t;
                    velDps = aDegS2 * t;
                }
                else if (t < tAcc + tCruise)
                {
                    double tc = t - tAcc;
                    posDeg = 0.5 * aDegS2 * tAcc * tAcc + vMax * tc;
                    velDps = vMax;
                }
                else
                {
                    double tr = tLeg - t;
                    posDeg = distDeg - 0.5 * aDegS2 * tr * tr;
                    velDps = aDegS2 * tr;
                }
            }
            else if (t < tLeg + tHold)
            {
                posDeg = distDeg;
                velDps = 0.0;
            }
            else if (t < 2.0 * tLeg + tHold)
            {
                double tb = t - (tLeg + tHold);
                if (tb < tAcc)
                {
                    posDeg = distDeg - 0.5 * aDegS2 * tb * tb;
                    velDps = -aDegS2 * tb;
                }
                else if (tb < tAcc + tCruise)
                {
                    double tc = tb - tAcc;
                    posDeg = distDeg - (0.5 * aDegS2 * tAcc * tAcc + vMax * tc);
                    velDps = -vMax;
                }
                else
                {
                    double tr = tLeg - tb;
                    posDeg = 0.5 * aDegS2 * tr * tr;
                    velDps = -aDegS2 * tr;
                }
            }
            else
            {
                posDeg = 0.0;
                velDps = 0.0;
            }

            _posTargetRad = _trajStartRad + (sgn * posDeg) * (Math.PI / 180.0);
            _trajVelRefRpm = (sgn * velDps) / 6.0;
        }
        else if (_trajType == TrajectoryType.Sinusoid)
        {
            double fHz = Math.Clamp(_trajParam, 0.10, 3.0);
            double tEnd = 2.0 / fHz;
            if (t < tEnd)
            {
                double wRad = 2.0 * Math.PI * fHz;
                double halfA = 0.5 * _trajAmpRad;
                _posTargetRad = _trajStartRad + halfA * (1.0 - Math.Cos(wRad * t));
                _trajVelRefRpm = (halfA * wRad * Math.Sin(wRad * t)) * (60.0 / (2.0 * Math.PI));
            }
            else
            {
                _posTargetRad = _trajStartRad;
                _trajVelRefRpm = 0.0;
            }
        }
    }

    private void PopulateLearnedCoggingLut()
    {
        // Authentic 12N14P A2212 spatial cogging harmonics measured on COM23 (v3.8.0 bench)
        int peak = 0;
        double sumSq = 0.0;
        for (int i = 0; i < EscProtocol.CoggingBinCount; i++)
        {
            double th = 2.0 * Math.PI * i / EscProtocol.CoggingBinCount;
            double v = 148.0 * Math.Sin(14.0 * th + 0.3)
                     + 79.0 * Math.Cos(12.0 * th - 0.5)
                     + 60.0 * Math.Sin(36.0 * th + 0.2)
                     + 28.0 * Math.Cos(28.0 * th)
                     + 27.0 * Math.Sin(7.0 * th);
            short ma = (short)Math.Clamp(Math.Round(v), -1200, 1200);
            _cogLutMa[i] = ma;
            int abs = Math.Abs(ma);
            if (abs > peak)
            {
                peak = abs;
            }
            sumSq += ma * ma;
        }
        _cogPeakMa = peak;
        _cogRmsMa = (int)Math.Round(Math.Sqrt(sumSq / EscProtocol.CoggingBinCount));
        _cogValid = true;
        _cogEnabled = true;
        _cogProgressPct = 100;
    }

    private void FinishSelfTerminatingFoc()
    {
        ClearOutputs();
        Mode = EscMode.Idle;
        _pendingLines.Add(FormatFoc());
    }

    private (int[] Raw, uint ZcdMask, int[] IPhMa, int ITotMa, int VBusMv, int[] VPhMv) SolvePhysics()
    {
        double vbus = Math.Max(0.0, VBusV);
        double[] phaseIA = [0.0, 0.0, 0.0];
        double?[] phaseV = [null, null, null];

        if (Mode == EscMode.Foc && _focState is not (FocState.Idle or FocState.FlyingStart))
        {
            double c = Math.Cos(_focThetaRad);
            double s = Math.Sin(_focThetaRad);
            double ia = _focIdA * c - _focIqA * s;
            double ib = _focIdA * s + _focIqA * c;
            phaseIA[0] = ia;
            phaseIA[1] = -0.5 * ia + 0.8660254 * ib;
            phaseIA[2] = -0.5 * ia - 0.8660254 * ib;
            double va = _focVdV * c - _focVqV * s;
            double vb = _focVdV * s + _focVqV * c;
            double vmid = 0.5 * vbus;
            phaseV[0] = Math.Clamp(vmid + va, 0.0, vbus);
            phaseV[1] = Math.Clamp(vmid - 0.5 * va + 0.8660254 * vb, 0.0, vbus);
            phaseV[2] = Math.Clamp(vmid - 0.5 * va - 0.8660254 * vb, 0.0, vbus);
        }

        double iIdle = vbus >= 6.0 ? 0.025 : 0.0;
        double extraBus = 0.0;
        if (Mode == EscMode.Foc && _focState != FocState.Idle)
        {
            double pElec = 1.5 * (_focVdV * _focIdA + _focVqV * _focIqA);
            extraBus = Math.Max(0.05, Math.Abs(pElec) / Math.Max(vbus, 6.0)) + 0.035;
        }
        double iTotalA = iIdle + extraBus;

        Span<double> pinMv = stackalloc double[8];
        for (int i = 0; i < 3; i++)
        {
            pinMv[i] = _hwZeroMv[i] - phaseIA[i] * EscProtocol.CurrSensMvPerA;
        }
        pinMv[3] = _hwZeroMv[3] + iTotalA * EscProtocol.CurrSensMvPerA;
        pinMv[4] = vbus * 1000.0 * EscProtocol.VdivRatio;
        for (int i = 0; i < 3; i++)
        {
            double pv = phaseV[i] ?? (0.5 * vbus);
            pinMv[5 + i] = pv * 1000.0 * EscProtocol.VdivRatio;
        }

        int[] raw = new int[8];
        for (int i = 0; i < 8; i++)
        {
            double val = pinMv[i] * EscProtocol.AdcMaxRaw / VddaMv;
            if (NoiseLsb > 0.0)
            {
                val += NextGaussian(0.0, NoiseLsb);
            }
            raw[i] = Math.Clamp((int)Math.Round(val), 0, EscProtocol.AdcMaxRaw);
        }

        Span<int> convMv = stackalloc int[8];
        for (int i = 0; i < 8; i++)
        {
            convMv[i] = (int)Math.Round(raw[i] * (double)VddaMv / EscProtocol.AdcMaxRaw);
        }
        int[] iPhMa =
        [
            (int)Math.Round(-(convMv[0] - _calZeroMv[0]) * 1000.0 / 40.0),
            (int)Math.Round(-(convMv[1] - _calZeroMv[1]) * 1000.0 / 40.0),
            (int)Math.Round(-(convMv[2] - _calZeroMv[2]) * 1000.0 / 40.0),
        ];
        int iTotMa = (int)Math.Round((convMv[3] - _calZeroMv[3]) * 1000.0 / 40.0);
        int vBusMv = (int)Math.Round(convMv[4] * EscProtocol.VdivInvRatio);
        int[] vPhMv =
        [
            (int)Math.Round(convMv[5] * EscProtocol.VdivInvRatio),
            (int)Math.Round(convMv[6] * EscProtocol.VdivInvRatio),
            (int)Math.Round(convMv[7] * EscProtocol.VdivInvRatio),
        ];
        return (raw, 0u, iPhMa, iTotMa, vBusMv, vPhMv);
    }

    private uint CheckFaults(bool checkUvp)
    {
        var (_, _, iPhMa, iTotMa, vBusMv, _) = SolvePhysics();
        uint f = 0;
        if (Math.Abs(iTotMa) > _imaxMa)
        {
            f |= (uint)EscFault.OcpTotal;
        }
        if (Math.Abs(iPhMa[0]) > _imaxMa || Math.Abs(iPhMa[1]) > _imaxMa || Math.Abs(iPhMa[2]) > _imaxMa)
        {
            f |= (uint)EscFault.OcpPhase;
        }
        if (vBusMv > _vmaxMv)
        {
            f |= (uint)EscFault.Ovp;
        }
        if (checkUvp && vBusMv < _vminMv)
        {
            f |= (uint)EscFault.Uvp;
        }
        return f;
    }

    private uint GetFetMask()
        => Mode == EscMode.Foc && _focState is not (FocState.Idle or FocState.FlyingStart) ? 0x3Fu : 0u;

    private void ClearOutputs()
    {
        _focState = FocState.Idle;
        _focRpmF = 0.0;
        _focIdA = 0.0;
        _focIqA = 0.0;
        _focIqRefA = 0.0;
        _focVdV = 0.0;
        _focVqV = 0.0;
        _focObsLocked = false;
        _focElapsedMs = 0;
        _focSpdInt = 0.0;
        _trajActive = false;
        _trajVelRefRpm = 0.0;
        _step6Duty = 0.0;
        _step6DutyInt = 0.0;
    }

    private void LatchFault(uint bit)
    {
        ClearOutputs();
        FaultMask |= bit;
        Mode = EscMode.Fault;
    }

    private void TouchHeartbeat()
    {
        _lastHbMs = TMs;
        _hbSeen = true;
    }

    private double NextGaussian(double mean, double sigma)
    {
        if (sigma <= 0.0)
        {
            return mean;
        }
        double u1 = Math.Max(1e-12, 1.0 - _rng.NextDouble());
        double u2 = 1.0 - _rng.NextDouble();
        return mean + sigma * Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2);
    }

    private static double Wrap2Pi(double rad)
    {
        double twoPi = 2.0 * Math.PI;
        double m = rad % twoPi;
        return m < 0.0 ? m + twoPi : m;
    }

    private static int ParseI(string s) => int.Parse(s, NumberStyles.Integer, CultureInfo.InvariantCulture);
}

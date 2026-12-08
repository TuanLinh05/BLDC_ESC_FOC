using System.Globalization;

namespace EscStudio.Core;

public enum LoadPreset
{
    NoLoad,
    Pullup1KOhmU,
    Pullup1KOhmV,
    Pullup1KOhmW,
    Load10OhmUV,
    Load10OhmVW,
    Load10OhmWU,
    Load4OhmUV,
    A2212Motor,
}

public sealed record LoadPresetChoice(LoadPreset Preset, string Label);

public sealed class EscBoardSimulator
{
    private static readonly (int Hi, int Lo)[] Step6Pairs =
    [
        (0, 1), (0, 2), (1, 2), (1, 0), (2, 0), (2, 1),
    ];

    public static readonly IReadOnlyList<LoadPresetChoice> AllLoadChoices =
    [
        new(LoadPreset.NoLoad, "No Load (Open Terminals)"),
        new(LoadPreset.Pullup1KOhmU, "1 kOhm Pull-up (+12V -> U)"),
        new(LoadPreset.Pullup1KOhmV, "1 kOhm Pull-up (+12V -> V)"),
        new(LoadPreset.Pullup1KOhmW, "1 kOhm Pull-up (+12V -> W)"),
        new(LoadPreset.Load10OhmUV, "10 Ohm Load (U <-> V)"),
        new(LoadPreset.Load10OhmVW, "10 Ohm Load (V <-> W)"),
        new(LoadPreset.Load10OhmWU, "10 Ohm Load (W <-> U)"),
        new(LoadPreset.Load4OhmUV, "4 Ohm Heavy (U <-> V)"),
        new(LoadPreset.A2212Motor, "Motor A2212 1000KV (7 PP)"),
    ];

    private readonly Random _rng = new(42);
    private readonly List<string> _pendingLines = [];
    private readonly double[] _hwZeroMv;
    private readonly int[] _calZeroMv;
    private readonly string[] _staticPhase = ["OFF", "OFF", "OFF"];
    private readonly List<ScopeSample> _scopeSamples = [];

    public double VBusV { get; set; }
    public int VddaMv { get; }
    public LoadPreset Load { get; set; }
    public double NoiseLsb { get; }
    public int TMs { get; private set; }
    public EscMode Mode { get; private set; } = EscMode.Idle;
    public uint FaultMask { get; private set; }
    public int StreamMs { get; private set; } = 50;
    public bool Calibrated { get; private set; }

    // Limits
    private int _imaxMa = 2000;
    private int _vminMv = 9000;
    private int _vmaxMv = 15500;
    private int _maxDutyPm = 600;
    private int _hbTimeoutMs = 600;
    private int _lastHbMs;
    private bool _hbSeen;

    // Static / Open Step6
    private int _step6Idx;
    private int _step6PeriodMs = 50;
    private int _step6ElapsedMs;
    private bool _pulseActive;
    private int _pulseRemMs;

    // 6-Step Sensorless
    private SlState _slState = SlState.Idle;
    private int _slStepIdx;
    private int _slDir;
    private bool _slPiMode;
    private int _slTargetDutyPm;
    private double _slActiveDutyPm;
    private int _slTargetRpm;
    private double _slRpmF;
    private int _slTStepUs = 20000;
    private int _slElapsedMs;
    private int _slZcdLocks;
    private int _slZcdMisses;
    private double _slPiInt = 120.0;
    private int _slPolePairs = 7;
    private int _slAlignDutyPm = 75;
    private int _slAlignMs = 250;
    private int _slRampDutyPm = 90;
    private int _slRampStartUs = 13000;
    private int _slRampEndUs = 1400;
    private int _slBlankingPct = 10;
    private int _slZcdFilter = 2;
    private int _slAdvanceDeg = 10;
    private int _slKpMilli = 28;
    private int _slKiMilli = 145;

    // FOC v3.5
    private FocState _focState = FocState.Idle;
    private FocSensorMode _focSensor = FocSensorMode.Observer;
    private FocState _focTargetMode = FocState.ClosedRpm;
    private int _focDir;
    private double _focThetaRad;
    private double _focRpmF;
    private double _focTargetRpm;
    private double _focIdA;
    private double _focIqA;
    private double _focIqRefA;
    private double _focVdV;
    private double _focVqV;
    private bool _focObsLocked;
    private int _focElapsedMs;
    private double _focSpdInt;
    private bool _focEncPresent = true;
    private readonly bool _focEncCal = false;
    private readonly int _focEncZeroMdeg = 0;
    private readonly int _focEncDir = 1;
    private bool _focIdentDone;
    private bool _focIdentLsDone;
    private bool _focIdentFluxDone;

    private int _focPolePairs = 7;
    private int _focRsMohm = 105;
    private int _focLsUh = 25;
    private int _focFluxUwb = 895;
    private int _focObsDtPm = 21;
    private int _focCurrBwHz = 250;
    private int _focIqMaxMa = 6000;
    private int _focObsBwRads = 2000;
    private int _focSpdKpUa = 2000;
    private int _focSpdKiUa = 12000;
    private int _focSlewRpmS = 6000;
    private int _focFwMaxMa;
    private int _focRegenStartMv = 12800;
    private int _focRegenMaxMv = 13600;
    private int _focFlyEn = 1;
    private int _focDobBwHz = 15;
    private int _focJ0p1Ukgm2 = 45;
    private int _focModMaxPm = 900;
    private int _focDeadtimePm = 12;
    private int _focH6KrMohm = 700;
    private int _focDelayCompEn = 1;

    // Scope & Perf
    private int _scopeState;
    private int _scopeDecim = 1;
    private int _scopeTrig;
    private int _scopeAvg = 1;
    private int _isrLast0p1Us = 238;
    private int _isrMax0p1Us = 264;
    private int _isrOverruns;
    private int _isrCount = 16000;

    public EscBoardSimulator(
        double vBusV = 12.0,
        int vddaMv = 3300,
        LoadPreset load = LoadPreset.A2212Motor,
        double noiseLsb = 1.5)
    {
        VBusV = vBusV;
        VddaMv = vddaMv;
        Load = load;
        NoiseLsb = noiseLsb;
        double half = vddaMv / 2.0;
        _hwZeroMv = [half, half, half, half];
        int halfInt = vddaMv / 2;
        _calZeroMv = [halfInt, halfInt, halfInt, halfInt];
    }

    public IReadOnlyList<string> DrainPendingLines()
    {
        if (_pendingLines.Count == 0)
        {
            return [];
        }
        var copy = _pendingLines.ToArray();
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

            bool active = IsActive();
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
            if (_hbSeen && (TMs - _lastHbMs) > _hbTimeoutMs)
            {
                LatchFault((uint)EscFault.Watchdog);
                continue;
            }
            if (Mode == EscMode.Static && _pulseActive)
            {
                if (inc >= _pulseRemMs)
                {
                    ClearOutputs();
                    Mode = EscMode.Idle;
                    continue;
                }
                _pulseRemMs -= inc;
            }
            if (Mode == EscMode.Step6)
            {
                _step6ElapsedMs += inc;
                if (_step6ElapsedMs >= _step6PeriodMs)
                {
                    _step6ElapsedMs %= _step6PeriodMs;
                    _step6Idx = (_step6Idx + 1) % 6;
                }
            }
            if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
            {
                StepSensorless(inc);
            }
            if (Mode == EscMode.Foc && _focState != FocState.Idle)
            {
                StepFoc(inc);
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

    public string FormatSensorless()
    {
        int pp = Math.Max(1, _slPolePairs);
        int rpm = _slState is SlState.Ramp or SlState.Closed ? (int)Math.Round(_slRpmF) : 0;
        int erpm = rpm * pp;
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"SL,{TMs},{(int)_slState},{_slStepIdx % 6},{_slDir}," +
            $"{(int)Math.Round(_slActiveDutyPm)},{_slTStepUs},{erpm},{rpm}," +
            $"{_slTargetRpm},{_slZcdLocks},{_slZcdMisses},{(_slPiMode ? 1 : 0)}"));
    }

    public string FormatFoc()
    {
        double twoPi = 2.0 * Math.PI;
        double mod = ((_focThetaRad % twoPi) + twoPi) % twoPi;
        int thetaMdeg = (int)Math.Round(mod * (180000.0 / Math.PI));
        return EscProtocol.WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"FOC,{TMs},{(int)_focState},{(int)_focSensor},{thetaMdeg}," +
            $"{(int)Math.Round(_focRpmF)},{(int)Math.Round(_focIdA * 1000.0)}," +
            $"{(int)Math.Round(_focIqA * 1000.0)},{(int)Math.Round(_focIqRefA * 1000.0)}," +
            $"{(int)Math.Round(_focVdV * 1000.0)},{(int)Math.Round(_focVqV * 1000.0)}," +
            $"{(_focObsLocked ? 1 : 0)}"));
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

        if (cmd == "STOP")
        {
            ClearOutputs();
            if (Mode != EscMode.Fault)
            {
                Mode = EscMode.Idle;
            }
            return EscProtocol.WrapFrame("OK,STOP");
        }
        if (cmd == "PING")
        {
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,PING");
        }
        if (cmd == "CLEAR")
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
        if (cmd == "INFO")
        {
            return EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"OK,INFO,3.5.0-foc-sensorless-sim,{_imaxMa},{_vminMv},{_vmaxMv}," +
                $"{_maxDutyPm},{(Calibrated ? 1 : 0)}," +
                $"{_calZeroMv[0]},{_calZeroMv[1]},{_calZeroMv[2]},{_calZeroMv[3]}"));
        }
        if (cmd == "LIMIT" && tok.Length == 5)
        {
            int imax = ParseI(tok[1]);
            int vmin = ParseI(tok[2]);
            int vmax = ParseI(tok[3]);
            int maxDuty = ParseI(tok[4]);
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
        if (cmd == "CAL_ZERO")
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
        if (cmd == "STREAM" && tok.Length == 2)
        {
            int period = ParseI(tok[1]);
            if (period != 0 && (period < 20 || period > 1000))
            {
                return EscProtocol.WrapFrame("ERR,STREAM_RANGE");
            }
            StreamMs = period;
            return EscProtocol.WrapFrame("OK,STREAM");
        }
        if (cmd == "SL_START" && tok.Length == 3)
        {
            int duty = ParseI(tok[1]);
            int dir = ParseI(tok[2]);
            if (Mode == EscMode.Fault || dir is not (0 or 1))
            {
                return EscProtocol.WrapFrame("ERR,SL_START_REJECT");
            }
            if (duty == 0)
            {
                ClearOutputs();
                Mode = EscMode.Idle;
                return EscProtocol.WrapFrame("OK,SL_START");
            }
            if (duty < 80 || duty > _maxDutyPm || CheckFaults(true) != 0)
            {
                return EscProtocol.WrapFrame("ERR,SL_START_REJECT");
            }
            if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
            {
                if (dir != _slDir)
                {
                    return EscProtocol.WrapFrame("ERR,SL_START_REJECT");
                }
                _slPiMode = false;
                _slTargetDutyPm = duty;
                _slTargetRpm = 0;
            }
            else
            {
                ClearOutputs();
                Mode = EscMode.Sensorless;
                _slState = SlState.Align;
                _slDir = dir;
                _slPiMode = false;
                _slTargetDutyPm = duty;
                _slActiveDutyPm = _slAlignDutyPm;
                _slElapsedMs = 0;
                _slTStepUs = _slRampStartUs;
            }
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,SL_START");
        }
        if (cmd == "SL_RPM" && tok.Length == 3)
        {
            int rpm = ParseI(tok[1]);
            int dir = ParseI(tok[2]);
            if (Mode == EscMode.Fault || dir is not (0 or 1))
            {
                return EscProtocol.WrapFrame("ERR,SL_RPM_REJECT");
            }
            if (rpm == 0)
            {
                ClearOutputs();
                Mode = EscMode.Idle;
                return EscProtocol.WrapFrame("OK,SL_RPM");
            }
            if (rpm < 500 || rpm > 15000 || CheckFaults(true) != 0)
            {
                return EscProtocol.WrapFrame("ERR,SL_RPM_REJECT");
            }
            if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
            {
                if (dir != _slDir)
                {
                    return EscProtocol.WrapFrame("ERR,SL_RPM_REJECT");
                }
                if (!_slPiMode)
                {
                    _slPiInt = _slActiveDutyPm;
                }
                _slPiMode = true;
                _slTargetRpm = rpm;
            }
            else
            {
                ClearOutputs();
                Mode = EscMode.Sensorless;
                _slState = SlState.Align;
                _slDir = dir;
                _slPiMode = true;
                _slTargetRpm = rpm;
                _slTargetDutyPm = _slRampDutyPm;
                _slActiveDutyPm = _slAlignDutyPm;
                _slElapsedMs = 0;
                _slTStepUs = _slRampStartUs;
            }
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,SL_RPM");
        }
        if (cmd == "SL_CFG" && tok.Length == 10)
        {
            int pp = ParseI(tok[1]), ad = ParseI(tok[2]), ams = ParseI(tok[3]);
            int rd = ParseI(tok[4]), rs = ParseI(tok[5]), re = ParseI(tok[6]);
            int blk = ParseI(tok[7]), flt = ParseI(tok[8]), adv = ParseI(tok[9]);
            if (pp < 1 || pp > 24 || ad < 30 || ad > 350 || ams < 50 || ams > 2000 ||
                rd < 50 || rd > 400 || rs < 2000 || rs > 50000 || re < 400 || re >= rs ||
                blk < 5 || blk > 40 || flt < 1 || flt > 8 || adv < 0 || adv > 15)
            {
                return EscProtocol.WrapFrame("ERR,SL_CFG_RANGE");
            }
            _slPolePairs = pp;
            _slAlignDutyPm = ad;
            _slAlignMs = ams;
            _slRampDutyPm = rd;
            _slRampStartUs = rs;
            _slRampEndUs = re;
            _slBlankingPct = blk;
            _slZcdFilter = flt;
            _slAdvanceDeg = adv;
            return EscProtocol.WrapFrame("OK,SL_CFG");
        }
        if (cmd == "SL_PI" && tok.Length == 3)
        {
            int kp = ParseI(tok[1]), ki = ParseI(tok[2]);
            if (kp < 0 || kp > 5000 || ki < 0 || ki > 20000)
            {
                return EscProtocol.WrapFrame("ERR,SL_PI_RANGE");
            }
            _slKpMilli = kp;
            _slKiMilli = ki;
            return EscProtocol.WrapFrame("OK,SL_PI");
        }
        if (cmd == "FOC_IQ" && tok.Length == 3)
        {
            int iqMa = ParseI(tok[1]);
            int smRaw = ParseI(tok[2]);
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
            double iqA = iqMa * 0.001;
            int newDir = iqA < 0 ? 1 : 0;
            bool isSl = sensor is FocSensorMode.Observer or FocSensorMode.Smo or FocSensorMode.Hybrid;
            if (Mode != EscMode.Foc || _focState == FocState.Idle)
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
                if (_focState is FocState.OpenVq or FocState.IdentRs or FocState.IdentFlux or FocState.AlignEnc ||
                    _focSensor != sensor || (isSl && newDir != _focDir))
                {
                    return EscProtocol.WrapFrame("ERR,FOC_IQ_REJECT");
                }
                _focIqRefA = iqA;
                _focTargetMode = FocState.ClosedIq;
                if (_focState == FocState.ClosedRpm)
                {
                    _focState = FocState.ClosedIq;
                }
            }
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,FOC_IQ");
        }
        if (cmd == "FOC_RPM" && tok.Length == 4)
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
            if (rpm < 300 || rpm > 14000 || CheckFaults(true) != 0)
            {
                return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
            }
            bool isSl = sensor is FocSensorMode.Observer or FocSensorMode.Smo or FocSensorMode.Hybrid;
            if (Mode != EscMode.Foc || _focState == FocState.Idle)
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
                if (_focState is FocState.OpenVq or FocState.IdentRs or FocState.IdentFlux or FocState.AlignEnc ||
                    _focSensor != sensor || (isSl && dir != _focDir))
                {
                    return EscProtocol.WrapFrame("ERR,FOC_RPM_REJECT");
                }
                _focTargetRpm = rpm;
                _focTargetMode = FocState.ClosedRpm;
                if (_focState == FocState.ClosedIq)
                {
                    _focState = FocState.ClosedRpm;
                }
            }
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,FOC_RPM");
        }
        if (cmd == "FOC_CFG" && tok.Length == 8)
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
        if (cmd == "FOC_PI" && tok.Length == 3)
        {
            int kp = ParseI(tok[1]), ki = ParseI(tok[2]);
            if (kp < 0 || kp > 100000 || ki < 0 || ki > 1000000)
            {
                return EscProtocol.WrapFrame("ERR,FOC_PI_RANGE");
            }
            _focSpdKpUa = kp;
            _focSpdKiUa = ki;
            return EscProtocol.WrapFrame("OK,FOC_PI");
        }
        if (cmd == "FOC_IDENT")
        {
            if (Mode == EscMode.Fault || (Mode == EscMode.Foc && _focState != FocState.Idle) || CheckFaults(true) != 0)
            {
                return EscProtocol.WrapFrame("ERR,FOC_IDENT_REJECT");
            }
            ClearOutputs();
            Mode = EscMode.Foc;
            _focState = FocState.IdentRs;
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,FOC_IDENT");
        }
        if (cmd == "FOC_IDENT_FLUX")
        {
            if (Mode == EscMode.Fault || (Mode == EscMode.Foc && _focState != FocState.Idle) || CheckFaults(true) != 0)
            {
                return EscProtocol.WrapFrame("ERR,FOC_IDENT_FLUX_REJECT");
            }
            ClearOutputs();
            Mode = EscMode.Foc;
            _focState = FocState.IdentFlux;
            _lastHbMs = TMs;
            _hbSeen = true;
            return EscProtocol.WrapFrame("OK,FOC_IDENT_FLUX");
        }
        if (cmd == "FOC_ADV" && tok.Length == 6)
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
        if (cmd == "FOC_GET_ID")
        {
            int flags = (_focIdentDone ? 1 : 0) | (_focIdentLsDone ? 2 : 0) | (_focIdentFluxDone ? 4 : 0);
            return EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"OK,FOC_ID,{_focRsMohm},{_focLsUh},{_focFluxUwb},{_focObsDtPm},{flags:X2}"));
        }
        if (cmd == "FOC_V4" && tok.Length == 4)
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
        if (cmd == "FOC_V5" && tok.Length == 4)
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
        if (cmd == "FOC_PERF" && tok.Length is 1 or 2)
        {
            if (tok.Length == 2)
            {
                if (ParseI(tok[1]) != 0)
                {
                    return EscProtocol.WrapFrame("ERR,FOC_PERF_PARAM");
                }
                _isrMax0p1Us = _isrLast0p1Us;
                _isrOverruns = 0;
                _isrCount = 0;
            }
            return EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"OK,FOC_PERF,{_isrLast0p1Us},{_isrMax0p1Us},{_isrOverruns},{_isrCount}"));
        }
        if (cmd == "FOC_CAP" && tok.Length is 3 or 4)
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
        if (cmd == "FOC_CAP_STAT")
        {
            int fsHz = 16000 / Math.Max(1, _scopeDecim);
            return EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"OK,CAP_STAT,{_scopeState},{_scopeSamples.Count},{_scopeDecim},{fsHz},{_scopeAvg}"));
        }
        if (cmd == "FOC_CAP_GET" && tok.Length == 2)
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
        if (cmd == "FOC_CAP_DUMP")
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
        if (cmd == "ENC_INFO")
        {
            int pp = Math.Max(1, _focPolePairs);
            double twoPi = 2.0 * Math.PI;
            double mechRad = ((_focThetaRad / pp) % twoPi + twoPi) % twoPi;
            int raw14 = (int)Math.Round(mechRad * 16384.0 / twoPi) & 0x3FFF;
            int mdeg = (int)Math.Round(mechRad * (180000.0 / Math.PI));
            return EscProtocol.WrapFrame(string.Create(
                CultureInfo.InvariantCulture,
                $"OK,ENC_INFO,{(_focEncPresent ? 1 : 0)},{raw14},{mdeg},{(_focEncCal ? 1 : 0)},{_focEncZeroMdeg},{_focEncDir}"));
        }

        return EscProtocol.WrapFrame("ERR,UNKNOWN");
    }

    private void PopulateScopeCapture(int decim, int trig, int avg)
    {
        _scopeDecim = decim;
        _scopeTrig = trig;
        _scopeAvg = avg;
        double fs = 16000.0 / decim;
        double dt = 1.0 / fs;
        int pp = Math.Max(1, _focPolePairs);
        double rpm = Math.Abs(_focRpmF) > 50.0 ? _focRpmF : 3000.0;
        double iqA = Math.Abs(_focIqA) > 0.05 ? _focIqA : 1.5;
        double idA = _focIdA;
        int vdMv = (int)Math.Round(_focVdV * 1000.0);
        int vqMv = (int)Math.Round((Math.Abs(_focVqV) > 0.1 ? _focVqV : 2.4) * 1000.0);
        int vbusMv = (int)Math.Round(VBusV * 1000.0);
        double we = rpm * pp * (2.0 * Math.PI / 60.0);
        double th = trig == 1 ? 0.0 : _focThetaRad;
        double ovmH5 = _focModMaxPm > 950 ? 0.14
            : _focH6KrMohm >= 300 ? 0.025
            : _focDeadtimePm > 0 ? 0.08
            : 0.13;
        double sigma = 0.032 / Math.Sqrt(Math.Max(1, avg));

        _scopeSamples.Clear();
        for (int k = 0; k < EscProtocol.ScopeLen; k++)
        {
            double ang = (th + we * (k * dt)) % (2.0 * Math.PI);
            double c = Math.Cos(ang);
            double s = Math.Sin(ang);
            double ia = idA * c - iqA * s + ovmH5 * iqA * Math.Sin(5.0 * ang) + NextGaussian(0.0, sigma);
            double ib = idA * s + iqA * c - ovmH5 * iqA * Math.Cos(5.0 * ang) + NextGaussian(0.0, sigma);
            double iu = ia;
            double iv = -0.5 * ia + 0.8660254 * ib;
            double iw = -0.5 * ia - 0.8660254 * ib;
            int thCdeg = (int)Math.Round(ang * (18000.0 / Math.PI)) % 36000;
            if (thCdeg < 0)
            {
                thCdeg += 36000;
            }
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

    private void StepSensorless(int dtMs)
    {
        _slElapsedMs += dtMs;
        int pp = Math.Max(1, _slPolePairs);
        int delta = _slDir == 0 ? 1 : 5;
        if (_slState == SlState.Align)
        {
            _slActiveDutyPm = Math.Min(_slAlignDutyPm, _maxDutyPm);
            _slRpmF = 0.0;
            if (_slElapsedMs >= _slAlignMs)
            {
                _slState = SlState.Ramp;
                _slElapsedMs = 0;
                _slTStepUs = _slRampStartUs;
                _slActiveDutyPm = Math.Min(_slRampDutyPm, _maxDutyPm);
            }
        }
        else if (_slState == SlState.Ramp)
        {
            _slStepIdx = (_slStepIdx + delta) % 6;
            _slTStepUs = Math.Max(_slRampEndUs, (int)(_slTStepUs * 0.94));
            _slRpmF = 10_000_000.0 / (_slTStepUs * pp);
            _slZcdLocks++;
            if (_slTStepUs <= _slRampEndUs && _slZcdLocks >= 6)
            {
                _slState = SlState.Closed;
                _slPiInt = _slActiveDutyPm;
            }
        }
        else if (_slState == SlState.Closed)
        {
            _slStepIdx = (_slStepIdx + delta) % 6;
            _slZcdLocks = Math.Min(60000, _slZcdLocks + 1);
            double desired;
            if (_slPiMode)
            {
                double err = _slTargetRpm - _slRpmF;
                double kp = _slKpMilli / 1000.0;
                double ki = _slKiMilli / 1000.0;
                _slPiInt = Math.Clamp(_slPiInt + err * ki * (dtMs / 1000.0), 80.0, _maxDutyPm);
                desired = Math.Clamp(_slPiInt + err * kp, 80.0, _maxDutyPm);
            }
            else
            {
                desired = Math.Min(_slTargetDutyPm, _maxDutyPm);
            }
            double maxDelta = 600.0 * (dtMs / 1000.0);
            double diff = desired - _slActiveDutyPm;
            _slActiveDutyPm = Math.Abs(diff) > maxDelta ? _slActiveDutyPm + Math.CopySign(maxDelta, diff) : desired;

            double targetMech = (_slActiveDutyPm / 1000.0) * Math.Max(VBusV, 0.0) * 900.0;
            double alpha = Math.Min(1.0, dtMs / 90.0);
            _slRpmF += (targetMech - _slRpmF) * alpha;
            double erpm = Math.Max(100.0, _slRpmF * pp);
            _slTStepUs = Math.Clamp((int)Math.Round(10_000_000.0 / erpm), 100, 50000);
        }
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
                    ClearOutputs();
                    Mode = EscMode.Idle;
                    _pendingLines.Add(FormatFoc());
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
                    ClearOutputs();
                    Mode = EscMode.Idle;
                    _pendingLines.Add(FormatFoc());
                    return;
                }
                break;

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
                _focObsLocked = _focSensor is FocSensorMode.Observer or FocSensorMode.Smo or FocSensorMode.Hybrid;
                _focIdA = 0.0;
                _focIqA += (_focIqRefA - _focIqA) * Math.Min(1.0, dtS * 40.0);
                double tgtRpm = Math.Clamp(_focIqA * 2800.0, -6000.0, 6000.0);
                _focRpmF += (tgtRpm - _focRpmF) * Math.Min(1.0, dtS * 6.0);
                double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
                _focVdV = 0.0;
                _focVqV = _focIqA * rs + flux * we;
                break;
            }

            case FocState.ClosedRpm:
            {
                _focObsLocked = _focSensor is FocSensorMode.Observer or FocSensorMode.Smo or FocSensorMode.Hybrid;
                double refRpm = _focTargetRpm * sign;
                double err = refRpm - _focRpmF;
                double kp = _focSpdKpUa * 1e-6;
                double ki = _focSpdKiUa * 1e-6;
                _focSpdInt = Math.Clamp(_focSpdInt + err * ki * dtS, -iqMax, iqMax);
                _focIqRefA = Math.Clamp(_focSpdInt + err * kp, -iqMax, iqMax);
                _focIdA = 0.0;
                _focIqA += (_focIqRefA - _focIqA) * Math.Min(1.0, dtS * 50.0);
                double steadyRpm = (_focIqA - 0.12 * sign) * 6500.0;
                _focRpmF += (steadyRpm - _focRpmF) * Math.Min(1.0, dtS * 6.5);
                double we = _focRpmF * pp * (2.0 * Math.PI / 60.0);
                _focVdV = 0.0;
                _focVqV = _focIqA * rs + flux * we;
                break;
            }
        }

        double weNow = _focRpmF * pp * (2.0 * Math.PI / 60.0);
        _focThetaRad = (_focThetaRad + weNow * dtS) % (2.0 * Math.PI);
    }

    private (int[] Raw, uint ZcdMask, int[] IPhMa, int ITotMa, int VBusMv, int[] VPhMv) SolvePhysics()
    {
        double vbus = Math.Max(0.0, VBusV);
        double?[] phaseV = [null, null, null];
        double[] phaseIA = [0.0, 0.0, 0.0];

        if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
        {
            var (hi, lo) = Step6Pairs[_slStepIdx % 6];
            double duty = _slActiveDutyPm / 1000.0;
            phaseV[hi] = vbus * duty;
            phaseV[lo] = 0.0;
            double iMotor = 0.35 + 1.1 * duty;
            phaseIA[hi] += iMotor;
            phaseIA[lo] -= iMotor;
        }
        else if (Mode == EscMode.Foc && _focState is not (FocState.Idle or FocState.FlyingStart))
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

        double extraIBusA = 0.0;
        double gBot = 1.0 / 2400.0;
        double gTop = 1.0 / 10000.0;
        double gStar = 1.0 / 10000.0;

        Span<double> g = stackalloc double[3];
        Span<double> src = stackalloc double[3];
        for (int i = 0; i < 3; i++)
        {
            if (phaseV[i] is double pv)
            {
                g[i] = gBot + gStar + gTop;
                src[i] = pv * gTop;
            }
            else
            {
                g[i] = gBot + gStar;
                src[i] = 0.0;
            }
        }

        double denom = 3.0 - (gStar / g[0] + gStar / g[1] + gStar / g[2]);
        double vn = (src[0] / g[0] + src[1] / g[1] + src[2] / g[2]) / denom;
        Span<double> uPinV = stackalloc double[3];
        uint zcdMask = 0;
        for (int i = 0; i < 3; i++)
        {
            uPinV[i] = (src[i] + gStar * vn) / g[i];
            if (uPinV[i] > vn + 0.005)
            {
                zcdMask |= 1u << i;
            }
        }

        double iIdle = vbus >= 6.0 ? 0.020 : 0.0;
        double iPwm = Mode is EscMode.Pwm or EscMode.Step6 or EscMode.Sensorless or EscMode.Foc ? 0.035 : 0.0;
        if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
        {
            extraIBusA += 0.35 + 1.1 * (_slActiveDutyPm / 1000.0);
        }
        else if (Mode == EscMode.Foc && _focState != FocState.Idle)
        {
            double pElec = 1.5 * (_focVdV * _focIdA + _focVqV * _focIqA);
            extraIBusA += Math.Max(0.05, pElec / Math.Max(vbus, 6.0));
        }
        double iTotalA = iIdle + iPwm + extraIBusA;

        Span<double> pinMv = stackalloc double[8];
        for (int i = 0; i < 3; i++)
        {
            pinMv[i] = _hwZeroMv[i] - phaseIA[i] * EscProtocol.CurrSensMvPerA;
        }
        pinMv[3] = _hwZeroMv[3] + iTotalA * EscProtocol.CurrSensMvPerA;
        pinMv[4] = vbus * 1000.0 * EscProtocol.VdivRatio;
        for (int i = 0; i < 3; i++)
        {
            pinMv[5 + i] = uPinV[i] * 1000.0;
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
        return (raw, zcdMask, iPhMa, iTotMa, vBusMv, vPhMv);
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
    {
        if (Mode is EscMode.Idle or EscMode.Fault)
        {
            return 0;
        }
        if (Mode == EscMode.Sensorless && _slState != SlState.Idle)
        {
            var (hi, lo) = Step6Pairs[_slStepIdx % 6];
            return (1u << (hi * 2)) | (1u << (lo * 2 + 1));
        }
        if (Mode == EscMode.Foc && _focState is not (FocState.Idle or FocState.FlyingStart))
        {
            return 0x3F;
        }
        return 0;
    }

    private void ClearOutputs()
    {
        Array.Fill(_staticPhase, "OFF");
        _pulseActive = false;
        _pulseRemMs = 0;
        _step6ElapsedMs = 0;
        _slState = SlState.Idle;
        _slPiMode = false;
        _slTargetDutyPm = 0;
        _slActiveDutyPm = 0.0;
        _slTargetRpm = 0;
        _slRpmF = 0.0;
        _slZcdLocks = 0;
        _slZcdMisses = 0;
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
    }

    private void LatchFault(uint bit)
    {
        ClearOutputs();
        FaultMask |= bit;
        Mode = EscMode.Fault;
    }

    private bool IsActive() => Mode is EscMode.Static or EscMode.Pwm or EscMode.Step6 or EscMode.Sensorless or EscMode.Foc;

    private double NextGaussian(double mean, double sigma)
    {
        double u1 = Math.Max(1e-12, 1.0 - _rng.NextDouble());
        double u2 = 1.0 - _rng.NextDouble();
        return mean + sigma * Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Sin(2.0 * Math.PI * u2);
    }

    private static int ParseI(string s) => int.Parse(s, NumberStyles.Integer, CultureInfo.InvariantCulture);
}

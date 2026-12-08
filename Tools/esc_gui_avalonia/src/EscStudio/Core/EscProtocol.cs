using System.Globalization;
using System.Text;

namespace EscStudio.Core;

public enum EscMode : byte
{
    Idle = 0,
    Static = 1,
    Pwm = 2,
    Step6 = 3,
    Fault = 4,
    Sensorless = 5,
    Foc = 6,
}

public enum FocState : byte
{
    Idle = 0,
    OpenVq = 1,
    Align = 2,
    IfRamp = 3,
    ClosedIq = 4,
    ClosedRpm = 5,
    IdentRs = 6,
    AlignEnc = 7,
    FlyingStart = 8,
    IdentFlux = 9,
}

public enum FocSensorMode : byte
{
    OpenLoop = 0,
    Observer = 1,
    Mt6701 = 2,
    Smo = 3,
    Hybrid = 4,
}

public enum SlState : byte
{
    Idle = 0,
    Align = 1,
    Ramp = 2,
    Closed = 3,
}

public enum ScopeTrigger : byte
{
    Immed = 0,
    Theta0 = 1,
    Step = 2,
}

[Flags]
public enum EscFault : uint
{
    None = 0,
    OcpTotal = 1u << 0,
    OcpPhase = 1u << 1,
    Uvp = 1u << 2,
    Ovp = 1u << 3,
    Watchdog = 1u << 4,
    ShootThroughReq = 1u << 5,
    Sensor = 1u << 6,
    Stall = 1u << 7,
}

public readonly record struct TelemetryFrame(
    int TMs,
    EscMode Mode,
    uint FaultMask,
    uint FetMask,
    uint ZcdMask,
    int Raw0,
    int Raw1,
    int Raw2,
    int Raw3,
    int Raw4,
    int Raw5,
    int Raw6,
    int Raw7,
    int VddaMv,
    int IuMa,
    int IvMa,
    int IwMa,
    int ITotalMa,
    int VBusMv,
    int VuMv,
    int VvMv,
    int VwMv)
{
    public int KirchhoffErrorMa => IuMa + IvMa + IwMa;
}

public readonly record struct SensorlessFrame(
    int TMs,
    SlState State,
    int StepIdx,
    int Direction,
    int DutyPm,
    int TStepUs,
    int Erpm,
    int Rpm,
    int TargetRpm,
    int ZcdLocks,
    int ZcdMisses,
    bool PiMode);

public readonly record struct FocFrame(
    int TMs,
    FocState State,
    FocSensorMode SensorMode,
    int ThetaMdeg,
    int Rpm,
    int IdMa,
    int IqMa,
    int IqRefMa,
    int VdMv,
    int VqMv,
    bool ObsLocked)
{
    public double ThetaDeg => ThetaMdeg / 1000.0;
}

public readonly record struct ScopeSample(
    int Idx,
    int IuMa,
    int IvMa,
    int IwMa,
    int IdMa,
    int IqMa,
    int VdMv,
    int VqMv,
    int ThetaCdeg,
    int VbusMv,
    int Rpm)
{
    public double ThetaDeg => ThetaCdeg / 100.0;
}

public sealed record CalibResult(
    bool Calibrated,
    int VddaMv,
    int VBusMv,
    int ZeroU,
    int ZeroV,
    int ZeroW,
    int ZeroTot,
    int RsMohm,
    int LsUh,
    int FluxUwb,
    int DtPm,
    int IdFlags,
    bool EncPresent,
    bool EncCalibrated,
    bool FocIdentSupported);

public sealed record ProtocolResponse(bool Ok, string Tag, IReadOnlyList<string> Extra);

public static class EscProtocol
{
    public const int AdcMaxRaw = 4095;
    public const int DefaultVddaMv = 3300;
    public const double ShuntOhm = 0.002;
    public const double Ina240Gain = 20.0;
    public const double CurrSensMvPerA = 40.0;
    public const double VdivRTop = 10_000.0;
    public const double VdivRBot = 2_400.0;
    public const double VdivRatio = VdivRBot / (VdivRTop + VdivRBot);
    public const double VdivInvRatio = (VdivRTop + VdivRBot) / VdivRBot;
    public const int ScopeLen = 512;

    private static readonly (uint Bit, string Name)[] s_faultNames =
    [
        ((uint)EscFault.OcpTotal, "OCP_TOTAL"),
        ((uint)EscFault.OcpPhase, "OCP_PHASE"),
        ((uint)EscFault.Uvp, "UVP"),
        ((uint)EscFault.Ovp, "OVP"),
        ((uint)EscFault.Watchdog, "WATCHDOG"),
        ((uint)EscFault.ShootThroughReq, "SHOOT_THROUGH_REQ"),
        ((uint)EscFault.Sensor, "SENSOR_ERR"),
        ((uint)EscFault.Stall, "STALL"),
    ];

    public static ReadOnlySpan<(uint Bit, string Name)> FaultNames => s_faultNames;

    public static byte Crc8(ReadOnlySpan<byte> data)
    {
        byte crc = 0x00;
        foreach (byte b in data)
        {
            crc ^= b;
            for (int i = 0; i < 8; i++)
            {
                crc = (crc & 0x80) != 0 ? (byte)((crc << 1) ^ 0x07) : (byte)(crc << 1);
            }
        }
        return crc;
    }

    public static byte Crc8Ascii(ReadOnlySpan<char> ascii)
    {
        byte crc = 0x00;
        foreach (char ch in ascii)
        {
            byte b = ch <= 0x7F ? (byte)ch : (byte)'?';
            crc ^= b;
            for (int i = 0; i < 8; i++)
            {
                crc = (crc & 0x80) != 0 ? (byte)((crc << 1) ^ 0x07) : (byte)(crc << 1);
            }
        }
        return crc;
    }

    public static string WrapFrame(string payload)
    {
        byte crc = Crc8Ascii(payload.AsSpan());
        return string.Create(CultureInfo.InvariantCulture, $"{payload}*{crc:X2}\n");
    }

    public static bool TryVerifyFrame(ReadOnlySpan<char> line, out string payload)
    {
        ReadOnlySpan<char> clean = line.Trim();
        if (clean.Length < 4 || clean[^3] != '*')
        {
            payload = string.Empty;
            return false;
        }
        ReadOnlySpan<char> body = clean[..^3];
        if (!byte.TryParse(clean[^2..], NumberStyles.HexNumber, CultureInfo.InvariantCulture, out byte expected))
        {
            payload = string.Empty;
            return false;
        }
        if (Crc8Ascii(body) != expected)
        {
            payload = string.Empty;
            return false;
        }
        payload = body.ToString();
        return true;
    }

    public static string DecodeFaults(uint faultMask)
    {
        if (faultMask == 0)
        {
            return "NONE";
        }
        var names = new List<string>(4);
        foreach (var (bit, name) in FaultNames)
        {
            if ((faultMask & bit) != 0)
            {
                names.Add(name);
            }
        }
        return names.Count > 0 ? string.Join(", ", names) : $"0x{faultMask:X2}";
    }

    public static string BuildPing() => WrapFrame("PING");
    public static string BuildStop() => WrapFrame("STOP");
    public static string BuildClear() => WrapFrame("CLEAR");
    public static string BuildCalZero() => WrapFrame("CAL_ZERO");
    public static string BuildInfo() => WrapFrame("INFO");
    public static string BuildFocIdent() => WrapFrame("FOC_IDENT");
    public static string BuildFocIdentFlux() => WrapFrame("FOC_IDENT_FLUX");
    public static string BuildFocGetId() => WrapFrame("FOC_GET_ID");
    public static string BuildEncInfo() => WrapFrame("ENC_INFO");
    public static string BuildFocCapStat() => WrapFrame("FOC_CAP_STAT");
    public static string BuildFocCapDump() => WrapFrame("FOC_CAP_DUMP");
    public static string BuildFocPerf(bool reset = false) => WrapFrame(reset ? "FOC_PERF,0" : "FOC_PERF");

    public static string BuildStream(int periodMs)
    {
        if (periodMs != 0 && (periodMs < 20 || periodMs > 1000))
        {
            throw new ArgumentOutOfRangeException(nameof(periodMs), "Stream period must be 0 or 20..1000 ms.");
        }
        return WrapFrame($"STREAM,{periodMs}");
    }

    public static string BuildLimit(int imaxMa, int vminMv, int vmaxMv, int maxDutyPermille)
        => WrapFrame($"LIMIT,{imaxMa},{vminMv},{vmaxMv},{maxDutyPermille}");

    public static string BuildSlStart(int dutyPm, int direction)
    {
        if (dutyPm < 0 || dutyPm > 950)
        {
            throw new ArgumentOutOfRangeException(nameof(dutyPm), "duty_pm must be in 0..950.");
        }
        return WrapFrame($"SL_START,{dutyPm},{(direction != 0 ? 1 : 0)}");
    }

    public static string BuildSlRpm(int targetRpm, int direction)
    {
        if (targetRpm < 0 || targetRpm > 15000)
        {
            throw new ArgumentOutOfRangeException(nameof(targetRpm), "target_rpm must be in 0..15000.");
        }
        return WrapFrame($"SL_RPM,{targetRpm},{(direction != 0 ? 1 : 0)}");
    }

    public static string BuildSlCfg(
        int polePairs, int alignDutyPm, int alignMs,
        int rampDutyPm, int rampStartUs, int rampEndUs,
        int blankingPct, int zcdFilter, int advanceDeg)
        => WrapFrame(
            $"SL_CFG,{polePairs},{alignDutyPm},{alignMs},{rampDutyPm},{rampStartUs},{rampEndUs},{blankingPct},{zcdFilter},{advanceDeg}");

    public static string BuildSlPi(int kpMilli, int kiMilli)
    {
        if (kpMilli < 0 || kiMilli < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(kpMilli), "PI gains must be >= 0.");
        }
        return WrapFrame($"SL_PI,{kpMilli},{kiMilli}");
    }

    public static string BuildFocIq(int iqMa, FocSensorMode sensor = FocSensorMode.Hybrid)
    {
        if (iqMa < -15000 || iqMa > 15000)
        {
            throw new ArgumentOutOfRangeException(nameof(iqMa), "iq_ma must be in -15000..15000.");
        }
        if (sensor is not (FocSensorMode.Observer or FocSensorMode.Mt6701 or FocSensorMode.Smo or FocSensorMode.Hybrid))
        {
            throw new ArgumentOutOfRangeException(nameof(sensor), "Invalid closed-loop sensor mode.");
        }
        return WrapFrame($"FOC_IQ,{iqMa},{(int)sensor}");
    }

    public static string BuildFocRpm(int targetRpm, int direction, FocSensorMode sensor = FocSensorMode.Hybrid)
    {
        if (targetRpm < 0 || targetRpm > 14000)
        {
            throw new ArgumentOutOfRangeException(nameof(targetRpm), "target_rpm must be in 0..14000.");
        }
        if (sensor is not (FocSensorMode.Observer or FocSensorMode.Mt6701 or FocSensorMode.Smo or FocSensorMode.Hybrid))
        {
            throw new ArgumentOutOfRangeException(nameof(sensor), "Invalid closed-loop sensor mode.");
        }
        return WrapFrame($"FOC_RPM,{targetRpm},{(direction != 0 ? 1 : 0)},{(int)sensor}");
    }

    public static string BuildFocCfg(
        int polePairs, int rsMohm, int lsUh, int fluxUwb,
        int currBwHz, int iqMaxMa, int obsBwRads)
        => WrapFrame($"FOC_CFG,{polePairs},{rsMohm},{lsUh},{fluxUwb},{currBwHz},{iqMaxMa},{obsBwRads}");

    public static string BuildFocPi(int kpUaPerRpm, int kiUaPerRpms)
        => WrapFrame($"FOC_PI,{kpUaPerRpm},{kiUaPerRpms}");

    public static string BuildFocAdv(int slewRpmS, int fwMaxMa, int regenStartMv, int regenMaxMv, bool flyEn)
        => WrapFrame($"FOC_ADV,{slewRpmS},{fwMaxMa},{regenStartMv},{regenMaxMv},{(flyEn ? 1 : 0)}");

    public static string BuildFocV4(int dobBwHz, int j0p1Ukgm2, int modMaxPm)
        => WrapFrame($"FOC_V4,{dobBwHz},{j0p1Ukgm2},{modMaxPm}");

    public static string BuildFocV5(int dtCompPm, int h6KrMohm, bool delayCompEn = true)
        => WrapFrame($"FOC_V5,{dtCompPm},{h6KrMohm},{(delayCompEn ? 1 : 0)}");

    public static string BuildFocCap(int decim = 1, ScopeTrigger trig = ScopeTrigger.Theta0, int avg = 1)
    {
        if (decim < 1 || decim > 16)
        {
            throw new ArgumentOutOfRangeException(nameof(decim));
        }
        if (avg is not (1 or 2 or 4 or 8))
        {
            throw new ArgumentOutOfRangeException(nameof(avg));
        }
        if (avg > 1 && trig != ScopeTrigger.Theta0)
        {
            throw new ArgumentException("Coherent averaging requires Theta0 trigger.");
        }
        return avg > 1
            ? WrapFrame($"FOC_CAP,{decim},{(int)trig},{avg}")
            : WrapFrame($"FOC_CAP,{decim},{(int)trig}");
    }

    public static string BuildFocCapGet(int idx)
    {
        if (idx < 0 || idx >= ScopeLen)
        {
            throw new ArgumentOutOfRangeException(nameof(idx));
        }
        return WrapFrame($"FOC_CAP_GET,{idx}");
    }

    public static bool TryParseTelemetry(ReadOnlySpan<char> line, out TelemetryFrame frame)
    {
        frame = default;
        if (!TryVerifyFrame(line, out string payload) || !payload.StartsWith("TEL,", StringComparison.Ordinal))
        {
            return false;
        }
        string[] p = payload.Split(',');
        if (p.Length != 23)
        {
            return false;
        }
        if (!TryI(p[1], out int tMs) ||
            !TryI(p[2], out int mode) ||
            !TryHex(p[3], out uint fault) ||
            !TryHex(p[4], out uint fet) ||
            !TryHex(p[5], out uint zcd) ||
            !TryI(p[6], out int r0) || !TryI(p[7], out int r1) || !TryI(p[8], out int r2) || !TryI(p[9], out int r3) ||
            !TryI(p[10], out int r4) || !TryI(p[11], out int r5) || !TryI(p[12], out int r6) || !TryI(p[13], out int r7) ||
            !TryI(p[14], out int vdda) ||
            !TryI(p[15], out int iu) || !TryI(p[16], out int iv) || !TryI(p[17], out int iw) ||
            !TryI(p[18], out int itot) || !TryI(p[19], out int vbus) ||
            !TryI(p[20], out int vu) || !TryI(p[21], out int vv) || !TryI(p[22], out int vw))
        {
            return false;
        }
        frame = new TelemetryFrame(tMs, (EscMode)mode, fault, fet, zcd, r0, r1, r2, r3, r4, r5, r6, r7, vdda, iu, iv, iw, itot, vbus, vu, vv, vw);
        return true;
    }

    public static bool TryParseSensorless(ReadOnlySpan<char> line, out SensorlessFrame frame)
    {
        frame = default;
        if (!TryVerifyFrame(line, out string payload) || !payload.StartsWith("SL,", StringComparison.Ordinal))
        {
            return false;
        }
        string[] p = payload.Split(',');
        if (p.Length != 13)
        {
            return false;
        }
        if (!TryI(p[1], out int tMs) || !TryI(p[2], out int st) || !TryI(p[3], out int stepIdx) ||
            !TryI(p[4], out int dir) || !TryI(p[5], out int dutyPm) || !TryI(p[6], out int tStepUs) ||
            !TryI(p[7], out int erpm) || !TryI(p[8], out int rpm) || !TryI(p[9], out int tgt) ||
            !TryI(p[10], out int locks) || !TryI(p[11], out int misses) || !TryI(p[12], out int pi))
        {
            return false;
        }
        frame = new SensorlessFrame(tMs, (SlState)st, stepIdx, dir, dutyPm, tStepUs, erpm, rpm, tgt, locks, misses, pi != 0);
        return true;
    }

    public static bool TryParseFoc(ReadOnlySpan<char> line, out FocFrame frame)
    {
        frame = default;
        if (!TryVerifyFrame(line, out string payload) || !payload.StartsWith("FOC,", StringComparison.Ordinal))
        {
            return false;
        }
        string[] p = payload.Split(',');
        if (p.Length != 12)
        {
            return false;
        }
        if (!TryI(p[1], out int tMs) || !TryI(p[2], out int st) || !TryI(p[3], out int sm) ||
            !TryI(p[4], out int thetaMdeg) || !TryI(p[5], out int rpm) || !TryI(p[6], out int id) ||
            !TryI(p[7], out int iq) || !TryI(p[8], out int iqRef) || !TryI(p[9], out int vd) ||
            !TryI(p[10], out int vq) || !TryI(p[11], out int locked))
        {
            return false;
        }
        frame = new FocFrame(tMs, (FocState)st, (FocSensorMode)sm, thetaMdeg, rpm, id, iq, iqRef, vd, vq, locked != 0);
        return true;
    }

    public static bool TryParseScopeSample(ReadOnlySpan<char> line, out ScopeSample sample)
    {
        sample = default;
        if (!TryVerifyFrame(line, out string payload))
        {
            return false;
        }
        string[] p = payload.Split(',');
        int off;
        if (p.Length == 12 && p[0] == "CAP")
        {
            off = 1;
        }
        else if (p.Length == 13 && p[0] == "OK" && p[1] == "CAP")
        {
            off = 2;
        }
        else
        {
            return false;
        }
        if (!TryI(p[off + 0], out int idx) || !TryI(p[off + 1], out int iu) || !TryI(p[off + 2], out int iv) ||
            !TryI(p[off + 3], out int iw) || !TryI(p[off + 4], out int id) || !TryI(p[off + 5], out int iq) ||
            !TryI(p[off + 6], out int vd) || !TryI(p[off + 7], out int vq) || !TryI(p[off + 8], out int th) ||
            !TryI(p[off + 9], out int vbus) || !TryI(p[off + 10], out int rpm))
        {
            return false;
        }
        sample = new ScopeSample(idx, iu, iv, iw, id, iq, vd, vq, th, vbus, rpm);
        return true;
    }

    public static ProtocolResponse ParseResponse(ReadOnlySpan<char> line)
    {
        if (!TryVerifyFrame(line, out string payload))
        {
            return new ProtocolResponse(false, "BAD_CRC", []);
        }
        string[] parts = payload.Split(',');
        if (parts.Length < 2)
        {
            return new ProtocolResponse(false, payload, []);
        }
        bool ok = parts[0] == "OK";
        string tag = parts[1];
        string[] extra = parts.Length > 2 ? parts[2..] : [];
        return new ProtocolResponse(ok, tag, extra);
    }

    private static bool TryI(string s, out int v)
        => int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v);

    private static bool TryHex(string s, out uint v)
        => uint.TryParse(s, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out v);
}

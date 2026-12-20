using System.Globalization;

namespace EscDemoStudio.Core;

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
    ClosedPos = 10,
    IdSquare = 11,
    Step6Pos = 12,
    CalCogging = 13,
    Chime = 14,
}

public enum FocSensorMode : byte
{
    OpenLoop = 0,
    Observer = 1,
    Mt6701 = 2,
    Smo = 3,
    Hybrid = 4,
}

public enum TrajectoryType : byte
{
    Step = 0,
    Trapezoid = 1,
    Sinusoid = 2,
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

public readonly record struct TrajectoryFrame(
    int TMs,
    int PosRefMdeg,
    int PosMdeg,
    int VelRefDrpm,
    int VelDrpm,
    int IdMa,
    int IqMa,
    int Sector,
    int HiLoCode,
    int DutyPm)
{
    public double PosRefDeg => PosRefMdeg / 1000.0;
    public double PosDeg => PosMdeg / 1000.0;
    public double PosErrorDeg => (PosRefMdeg - PosMdeg) / 1000.0;
    public double VelRefRpm => VelRefDrpm / 10.0;
    public double VelRpm => VelDrpm / 10.0;
    public double DutyPct => DutyPm / 10.0;

    public string BridgeLabel
    {
        get
        {
            int hi = HiLoCode / 10;
            int lo = HiLoCode % 10;
            if (hi == lo || hi < 0 || hi > 2 || lo < 0 || lo > 2)
            {
                return "--";
            }
            char hiPh = hi switch { 0 => 'U', 1 => 'V', _ => 'W' };
            char loPh = lo switch { 0 => 'U', 1 => 'V', _ => 'W' };
            return $"{hiPh}+/{loPh}-";
        }
    }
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

public readonly record struct PosInfoSnapshot(
    int PosMdeg,
    int TargetMdeg,
    int ErrorMdeg,
    int KpMrpmDeg,
    int KiMrpmDegs,
    int KdMilli,
    int MaxRpm)
{
    public double PosDeg => PosMdeg / 1000.0;
    public double TargetDeg => TargetMdeg / 1000.0;
    public double ErrorDeg => ErrorMdeg / 1000.0;
}

public readonly record struct HomeInfoSnapshot(
    bool HomeCalibrated,
    int HomeMdeg,
    int BootSongId)
{
    public double HomeDeg => HomeMdeg / 1000.0;
}

public readonly record struct CogInfoSnapshot(
    bool Valid,
    bool Enabled,
    int PeakMa,
    int RmsMa,
    int ProgressPct);

public readonly record struct EncInfoSnapshot(
    bool Present,
    int Raw14Bit,
    int MechMdeg,
    bool Calibrated,
    int ZeroMdeg,
    int Direction)
{
    public double MechDeg => MechMdeg / 1000.0;
    public double ZeroDeg => ZeroMdeg / 1000.0;
}

public readonly record struct FocIdSnapshot(
    int RsMohm,
    int LsUh,
    int FluxUwb,
    int DtPm,
    int Flags);

public readonly record struct PerfSnapshot(
    int LastUsX10,
    int MaxUsX10,
    int Overruns,
    int DmaRateOrReg)
{
    public double LastUs => LastUsX10 / 10.0;
    public double MaxUs => MaxUsX10 / 10.0;
}

public readonly record struct InfoSnapshot(
    string Version,
    int ImaxMa,
    int VminMv,
    int VmaxMv,
    int MaxDutyPm,
    bool Calibrated,
    int ZeroU,
    int ZeroV,
    int ZeroW,
    int ZeroTot);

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
    int EncZeroMdeg,
    int EncDir,
    bool FocIdentSupported);

public sealed record ProtocolResponse(bool Ok, string Tag, IReadOnlyList<string> Extra);

public static class EscProtocol
{
    public const int AdcMaxRaw = 4095;
    public const int DefaultVddaMv = 3300;
    public const double CurrSensMvPerA = 40.0;
    public const double VdivRTop = 10_000.0;
    public const double VdivRBot = 2_400.0;
    public const double VdivRatio = VdivRBot / (VdivRTop + VdivRBot);
    public const double VdivInvRatio = (VdivRTop + VdivRBot) / VdivRBot;
    public const int ScopeLen = 512;
    public const int CoggingBinCount = 256;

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

    // Common safety & calibration builders
    public static string BuildPing() => WrapFrame("PING");
    public static string BuildStop() => WrapFrame("STOP");
    public static string BuildClear() => WrapFrame("CLEAR");
    public static string BuildCalZero() => WrapFrame("CAL_ZERO");
    public static string BuildInfo() => WrapFrame("INFO");
    public static string BuildFocIdent() => WrapFrame("FOC_IDENT");
    public static string BuildFocIdentFlux() => WrapFrame("FOC_IDENT_FLUX");
    public static string BuildFocAlign() => WrapFrame("FOC_ALIGN");
    public static string BuildFocGetId() => WrapFrame("FOC_GET_ID");
    public static string BuildEncInfo() => WrapFrame("ENC_INFO");
    public static string BuildFocCapStat() => WrapFrame("FOC_CAP_STAT");
    public static string BuildFocCapDump() => WrapFrame("FOC_CAP_DUMP");
    public static string BuildFocSave() => WrapFrame("FOC_SAVE");
    public static string BuildFocLoad() => WrapFrame("FOC_LOAD");
    public static string BuildFocNvmReset() => WrapFrame("FOC_NVM_RESET");
    public static string BuildFocPosZero() => WrapFrame("FOC_POS_ZERO");
    public static string BuildFocHomeSet() => WrapFrame("FOC_HOME_SET");
    public static string BuildFocHomeInfo() => WrapFrame("FOC_HOME_INFO");
    public static string BuildFocPosInfo() => WrapFrame("FOC_POS_INFO");
    public static string BuildFocCalCogging() => WrapFrame("FOC_CAL_COGGING");
    public static string BuildFocCogInfo() => WrapFrame("FOC_COG_INFO");

    public static string BuildFocPerf(int mode = 1)
    {
        if (mode < 0 || mode > 5)
        {
            throw new ArgumentOutOfRangeException(nameof(mode), "FOC_PERF mode must be 0..5.");
        }
        return mode == 1 ? WrapFrame("FOC_PERF") : WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_PERF,{mode}"));
    }

    public static string BuildStream(int periodMs)
    {
        if (periodMs != 0 && (periodMs < 20 || periodMs > 1000))
        {
            throw new ArgumentOutOfRangeException(nameof(periodMs), "Stream period must be 0 or 20..1000 ms.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"STREAM,{periodMs}"));
    }

    public static string BuildLimit(int imaxMa, int vminMv, int vmaxMv, int maxDutyPermille)
        => WrapFrame(string.Create(CultureInfo.InvariantCulture, $"LIMIT,{imaxMa},{vminMv},{vmaxMv},{maxDutyPermille}"));

    public static string BuildFocOpen(int vqMv, int erpm, int direction)
    {
        if (vqMv < 0 || vqMv > 4000)
        {
            throw new ArgumentOutOfRangeException(nameof(vqMv), "vq_mv must be 0..4000.");
        }
        if (vqMv > 0 && (erpm < 60 || erpm > 30000))
        {
            throw new ArgumentOutOfRangeException(nameof(erpm), "erpm must be 60..30000.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_OPEN,{vqMv},{erpm},{(direction != 0 ? 1 : 0)}"));
    }

    public static string BuildFocIq(int iqMa, FocSensorMode sensor = FocSensorMode.Mt6701)
    {
        if (iqMa < -15000 || iqMa > 15000)
        {
            throw new ArgumentOutOfRangeException(nameof(iqMa), "iq_ma must be -15000..15000.");
        }
        ValidateClosedSensor(sensor);
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_IQ,{iqMa},{(int)sensor}"));
    }

    public static string BuildFocRpm(int targetRpm, int direction, FocSensorMode sensor = FocSensorMode.Mt6701)
    {
        ValidateClosedSensor(sensor);
        int minRpm = sensor == FocSensorMode.Mt6701 ? 1 : 300;
        if (targetRpm != 0 && (targetRpm < minRpm || targetRpm > 14000))
        {
            throw new ArgumentOutOfRangeException(nameof(targetRpm), $"target_rpm must be 0 or {minRpm}..14000 for {sensor}.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_RPM,{targetRpm},{(direction != 0 ? 1 : 0)},{(int)sensor}"));
    }

    public static string BuildFocPos(int targetMdeg)
    {
        if (targetMdeg < -360_000_000 || targetMdeg > 360_000_000)
        {
            throw new ArgumentOutOfRangeException(nameof(targetMdeg), "target_mdeg must be -360000000..+360000000.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_POS,{targetMdeg}"));
    }

    public static string BuildFocPosCfg(int kpMrpmDeg, int kiMrpmDegs, int kdMilli, int maxRpm)
    {
        if (kpMrpmDeg < 0 || kpMrpmDeg > 50000 ||
            kiMrpmDegs < 0 || kiMrpmDegs > 50000 ||
            kdMilli < 0 || kdMilli > 1000 ||
            maxRpm < 100 || maxRpm > 6000)
        {
            throw new ArgumentOutOfRangeException(nameof(kpMrpmDeg), "FOC_POS_CFG arguments out of firmware bounds.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_POS_CFG,{kpMrpmDeg},{kiMrpmDegs},{kdMilli},{maxRpm}"));
    }

    public static string BuildFocTraj(TrajectoryType type, int ampMdeg, int param, int ffPct)
        => BuildTrajCore("FOC_TRAJ", type, ampMdeg, param, ffPct);

    public static string BuildStep6Traj(TrajectoryType type, int ampMdeg, int param, int ffPct)
        => BuildTrajCore("STEP6_TRAJ", type, ampMdeg, param, ffPct);

    private static string BuildTrajCore(string cmd, TrajectoryType type, int ampMdeg, int param, int ffPct)
    {
        if (ampMdeg < -36_000_000 || ampMdeg > 36_000_000)
        {
            throw new ArgumentOutOfRangeException(nameof(ampMdeg), "amp_mdeg must be -36000000..+36000000.");
        }
        if (ffPct < 0 || ffPct > 100)
        {
            throw new ArgumentOutOfRangeException(nameof(ffPct), "ff_pct must be 0..100.");
        }
        if (type == TrajectoryType.Trapezoid && (param < 30 || param > 6000))
        {
            throw new ArgumentOutOfRangeException(nameof(param), "Trapezoid cruise RPM must be 30..6000.");
        }
        if (type == TrajectoryType.Sinusoid && (param < 100 || param > 3000))
        {
            throw new ArgumentOutOfRangeException(nameof(param), "Sinusoid frequency mHz must be 100..3000 (0.10..3.00 Hz).");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"{cmd},{(int)type},{ampMdeg},{param},{ffPct}"));
    }

    public static string BuildFocCogEn(bool enable)
        => WrapFrame(enable ? "FOC_COG_EN,1" : "FOC_COG_EN,0");

    public static string BuildFocCogGet(int startBin)
    {
        if (startBin < 0 || startBin > CoggingBinCount - 8)
        {
            throw new ArgumentOutOfRangeException(nameof(startBin), "start_bin must be 0..248.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_COG_GET,{startBin}"));
    }

    public static string BuildFocIdSq(int ampMa, int freqHz)
    {
        if (ampMa < 100 || ampMa > 4000)
        {
            throw new ArgumentOutOfRangeException(nameof(ampMa), "amp_ma must be 100..4000.");
        }
        if (freqHz < 5 || freqHz > 500)
        {
            throw new ArgumentOutOfRangeException(nameof(freqHz), "freq_hz must be 5..500.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_ID_SQ,{ampMa},{freqHz}"));
    }

    public static string BuildFocChime(int songId)
    {
        if (songId < 0 || songId > 3)
        {
            throw new ArgumentOutOfRangeException(nameof(songId), "song_id must be 0..3.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_CHIME,{songId}"));
    }

    public static string BuildFocBootSong(int songId)
    {
        if (songId < -1 || songId > 3)
        {
            throw new ArgumentOutOfRangeException(nameof(songId), "boot song_id must be -1..3.");
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_BOOTSONG,{songId}"));
    }

    public static string BuildFocCfg(
        int polePairs, int rsMohm, int lsUh, int fluxUwb,
        int currBwHz, int iqMaxMa, int obsBwRads)
        => WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"FOC_CFG,{polePairs},{rsMohm},{lsUh},{fluxUwb},{currBwHz},{iqMaxMa},{obsBwRads}"));

    public static string BuildFocPi(int kpUaPerRpm, int kiUaPerRpms)
        => WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_PI,{kpUaPerRpm},{kiUaPerRpms}"));

    public static string BuildFocAdv(int slewRpmS, int fwMaxMa, int regenStartMv, int regenMaxMv, bool flyEn)
        => WrapFrame(string.Create(
            CultureInfo.InvariantCulture,
            $"FOC_ADV,{slewRpmS},{fwMaxMa},{regenStartMv},{regenMaxMv},{(flyEn ? 1 : 0)}"));

    public static string BuildFocV4(int dobBwHz, int j0p1Ukgm2, int modMaxPm)
        => WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_V4,{dobBwHz},{j0p1Ukgm2},{modMaxPm}"));

    public static string BuildFocV5(int dtCompPm, int h6KrMohm, bool delayCompEn = true)
        => WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_V5,{dtCompPm},{h6KrMohm},{(delayCompEn ? 1 : 0)}"));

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
            ? WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_CAP,{decim},{(int)trig},{avg}"))
            : WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_CAP,{decim},{(int)trig}"));
    }

    public static string BuildFocCapGet(int idx)
    {
        if (idx < 0 || idx >= ScopeLen)
        {
            throw new ArgumentOutOfRangeException(nameof(idx));
        }
        return WrapFrame(string.Create(CultureInfo.InvariantCulture, $"FOC_CAP_GET,{idx}"));
    }

    // Frame parsers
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

    public static bool TryParseTrajectory(ReadOnlySpan<char> line, out TrajectoryFrame frame)
    {
        frame = default;
        if (!TryVerifyFrame(line, out string payload) || !payload.StartsWith("TRJ,", StringComparison.Ordinal))
        {
            return false;
        }
        string[] p = payload.Split(',');
        if (p.Length != 11)
        {
            return false;
        }
        if (!TryI(p[1], out int tMs) || !TryI(p[2], out int posRef) || !TryI(p[3], out int pos) ||
            !TryI(p[4], out int velRef) || !TryI(p[5], out int vel) || !TryI(p[6], out int id) ||
            !TryI(p[7], out int iq) || !TryI(p[8], out int sec) || !TryI(p[9], out int hilo) ||
            !TryI(p[10], out int dutyPm))
        {
            return false;
        }
        frame = new TrajectoryFrame(tMs, posRef, pos, velRef, vel, id, iq, sec, hilo, dutyPm);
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

    public static bool TryParseInfo(ProtocolResponse resp, out InfoSnapshot info)
    {
        info = default;
        if (!resp.Ok || resp.Tag != "INFO" || resp.Extra.Count < 10)
        {
            return false;
        }
        if (!TryI(resp.Extra[1], out int imax) || !TryI(resp.Extra[2], out int vmin) ||
            !TryI(resp.Extra[3], out int vmax) || !TryI(resp.Extra[4], out int maxDuty) ||
            !TryI(resp.Extra[5], out int cal) || !TryI(resp.Extra[6], out int z0) ||
            !TryI(resp.Extra[7], out int z1) || !TryI(resp.Extra[8], out int z2) ||
            !TryI(resp.Extra[9], out int z3))
        {
            return false;
        }
        info = new InfoSnapshot(resp.Extra[0], imax, vmin, vmax, maxDuty, cal != 0, z0, z1, z2, z3);
        return true;
    }

    public static bool TryParseFocId(ProtocolResponse resp, out FocIdSnapshot id)
    {
        id = default;
        if (!resp.Ok || resp.Tag != "FOC_ID" || resp.Extra.Count < 5)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int rs) || !TryI(resp.Extra[1], out int ls) ||
            !TryI(resp.Extra[2], out int fl) || !TryI(resp.Extra[3], out int dt) ||
            !TryHex(resp.Extra[4], out uint flags))
        {
            return false;
        }
        id = new FocIdSnapshot(rs, ls, fl, dt, (int)flags);
        return true;
    }

    public static bool TryParseEncInfo(ProtocolResponse resp, out EncInfoSnapshot enc)
    {
        enc = default;
        if (!resp.Ok || resp.Tag != "ENC_INFO" || resp.Extra.Count < 6)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int pres) || !TryI(resp.Extra[1], out int raw14) ||
            !TryI(resp.Extra[2], out int mech) || !TryI(resp.Extra[3], out int cal) ||
            !TryI(resp.Extra[4], out int zero) || !TryI(resp.Extra[5], out int dir))
        {
            return false;
        }
        enc = new EncInfoSnapshot(pres != 0, raw14, mech, cal != 0, zero, dir);
        return true;
    }

    public static bool TryParsePosInfo(ProtocolResponse resp, out PosInfoSnapshot pos)
    {
        pos = default;
        if (!resp.Ok || resp.Tag != "POS_INFO" || resp.Extra.Count < 7)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int posM) || !TryI(resp.Extra[1], out int tgtM) ||
            !TryI(resp.Extra[2], out int errM) || !TryI(resp.Extra[3], out int kp) ||
            !TryI(resp.Extra[4], out int ki) || !TryI(resp.Extra[5], out int kd) ||
            !TryI(resp.Extra[6], out int maxRpm))
        {
            return false;
        }
        pos = new PosInfoSnapshot(posM, tgtM, errM, kp, ki, kd, maxRpm);
        return true;
    }

    public static bool TryParseHomeInfo(ProtocolResponse resp, out HomeInfoSnapshot home)
    {
        home = default;
        if (!resp.Ok || resp.Tag != "HOME_INFO" || resp.Extra.Count < 3)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int cal) || !TryI(resp.Extra[1], out int mdeg) ||
            !TryI(resp.Extra[2], out int song))
        {
            return false;
        }
        home = new HomeInfoSnapshot(cal != 0, mdeg, song);
        return true;
    }

    public static bool TryParseCogInfo(ProtocolResponse resp, out CogInfoSnapshot cog)
    {
        cog = default;
        if (!resp.Ok || resp.Tag != "COG_INFO" || resp.Extra.Count < 5)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int valid) || !TryI(resp.Extra[1], out int en) ||
            !TryI(resp.Extra[2], out int peak) || !TryI(resp.Extra[3], out int rms) ||
            !TryI(resp.Extra[4], out int pct))
        {
            return false;
        }
        cog = new CogInfoSnapshot(valid != 0, en != 0, peak, rms, pct);
        return true;
    }

    public static bool TryParseCogBin(ProtocolResponse resp, out int startBin, out short[] values)
    {
        startBin = 0;
        values = [];
        if (!resp.Ok || resp.Tag != "COG_BIN" || resp.Extra.Count < 9)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int st) || st < 0 || st > CoggingBinCount - 8)
        {
            return false;
        }
        var arr = new short[8];
        for (int i = 0; i < 8; i++)
        {
            if (!TryI(resp.Extra[i + 1], out int v))
            {
                return false;
            }
            arr[i] = (short)Math.Clamp(v, short.MinValue, short.MaxValue);
        }
        startBin = st;
        values = arr;
        return true;
    }

    public static bool TryParsePerf(ProtocolResponse resp, out PerfSnapshot perf)
    {
        perf = default;
        if (!resp.Ok || resp.Tag != "FOC_PERF" || resp.Extra.Count < 4)
        {
            return false;
        }
        if (!TryI(resp.Extra[0], out int last) || !TryI(resp.Extra[1], out int max) ||
            !TryI(resp.Extra[2], out int ovr) || !TryI(resp.Extra[3], out int rate))
        {
            return false;
        }
        perf = new PerfSnapshot(last, max, ovr, rate);
        return true;
    }

    private static void ValidateClosedSensor(FocSensorMode sensor)
    {
        if (sensor is not (FocSensorMode.Observer or FocSensorMode.Mt6701 or FocSensorMode.Smo or FocSensorMode.Hybrid))
        {
            throw new ArgumentOutOfRangeException(nameof(sensor), "Invalid closed-loop sensor mode.");
        }
    }

    private static bool TryI(string s, out int v)
        => int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v);

    private static bool TryHex(string s, out uint v)
        => uint.TryParse(s, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out v);
}

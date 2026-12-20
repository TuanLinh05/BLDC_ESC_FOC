using EscDemoStudio.Core;
using Xunit;

namespace EscDemoStudio.Tests;

public sealed class ProtocolAndAnalyzersTests
{
    [Fact]
    public void Crc8_Wrap_And_Verify_RoundTrip_And_Rejects_Corrupted_Frame()
    {
        string frame = EscProtocol.WrapFrame("FOC_POS,90000");
        Assert.EndsWith("\n", frame, StringComparison.Ordinal);
        Assert.True(EscProtocol.TryVerifyFrame(frame.AsSpan(), out string payload));
        Assert.Equal("FOC_POS,90000", payload);

        // Corrupt one character -> must fail CRC
        string bad = frame.Replace("90000", "90001", StringComparison.Ordinal);
        Assert.False(EscProtocol.TryVerifyFrame(bad.AsSpan(), out _));
        Assert.False(EscProtocol.TryVerifyFrame("".AsSpan(), out _));
        Assert.False(EscProtocol.TryVerifyFrame("NO_CRC".AsSpan(), out _));
    }

    [Fact]
    public void All_V39_Command_Builders_Format_Exact_Firmware_Syntax_And_Validate_Bounds()
    {
        AssertPayload("FOC_OPEN,450,2400,0", EscProtocol.BuildFocOpen(450, 2400, 0));
        AssertPayload("FOC_IQ,-1500,2", EscProtocol.BuildFocIq(-1500, FocSensorMode.Mt6701));
        AssertPayload("FOC_RPM,60,0,2", EscProtocol.BuildFocRpm(60, 0, FocSensorMode.Mt6701));
        AssertPayload("FOC_RPM,2500,1,4", EscProtocol.BuildFocRpm(2500, 1, FocSensorMode.Hybrid));
        AssertPayload("FOC_POS,90000", EscProtocol.BuildFocPos(90000));
        AssertPayload("FOC_POS,-1080000", EscProtocol.BuildFocPos(-1080000));
        AssertPayload("FOC_POS_ZERO", EscProtocol.BuildFocPosZero());
        AssertPayload("FOC_HOME_SET", EscProtocol.BuildFocHomeSet());
        AssertPayload("FOC_HOME_INFO", EscProtocol.BuildFocHomeInfo());
        AssertPayload("FOC_POS_INFO", EscProtocol.BuildFocPosInfo());
        AssertPayload("FOC_POS_CFG,6000,45000,150,1500", EscProtocol.BuildFocPosCfg(6000, 45000, 150, 1500));
        AssertPayload("FOC_TRAJ,1,360000,180,100", EscProtocol.BuildFocTraj(TrajectoryType.Trapezoid, 360000, 180, 100));
        AssertPayload("STEP6_TRAJ,2,360000,500,100", EscProtocol.BuildStep6Traj(TrajectoryType.Sinusoid, 360000, 500, 100));
        AssertPayload("FOC_CAL_COGGING", EscProtocol.BuildFocCalCogging());
        AssertPayload("FOC_COG_EN,1", EscProtocol.BuildFocCogEn(true));
        AssertPayload("FOC_COG_INFO", EscProtocol.BuildFocCogInfo());
        AssertPayload("FOC_COG_GET,248", EscProtocol.BuildFocCogGet(248));
        AssertPayload("FOC_ID_SQ,1500,100", EscProtocol.BuildFocIdSq(1500, 100));
        AssertPayload("FOC_CHIME,1", EscProtocol.BuildFocChime(1));
        AssertPayload("FOC_BOOTSONG,-1", EscProtocol.BuildFocBootSong(-1));
        AssertPayload("FOC_ALIGN", EscProtocol.BuildFocAlign());
        AssertPayload("FOC_SAVE", EscProtocol.BuildFocSave());
        AssertPayload("FOC_LOAD", EscProtocol.BuildFocLoad());
        AssertPayload("FOC_NVM_RESET", EscProtocol.BuildFocNvmReset());
        AssertPayload("FOC_PERF,2", EscProtocol.BuildFocPerf(2));
        AssertPayload("FOC_CAP,1,1,4", EscProtocol.BuildFocCap(1, ScopeTrigger.Theta0, 4));
        AssertPayload("FOC_CAP,1,2", EscProtocol.BuildFocCap(1, ScopeTrigger.Step, 1));

        // Guard boundary rejections
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocPos(360_000_001));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocRpm(100, 0, FocSensorMode.Hybrid));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocCogGet(249));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocIdSq(50, 100));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocIdSq(1500, 600));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocChime(4));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocBootSong(-2));
        Assert.Throws<ArgumentOutOfRangeException>(() => EscProtocol.BuildFocTraj(TrajectoryType.Trapezoid, 360000, 180, 101));
        Assert.Throws<ArgumentException>(() => EscProtocol.BuildFocCap(1, ScopeTrigger.Step, 4));
    }

    [Fact]
    public void Parsers_Decode_Trj_Foc_And_V39_Responses_Accurately()
    {
        string trjFrame = EscProtocol.WrapFrame("TRJ,1250,90000,89850,1800,1785,-12,420,4,10,285");
        Assert.True(EscProtocol.TryParseTrajectory(trjFrame.AsSpan(), out TrajectoryFrame trj));
        Assert.Equal(1250, trj.TMs);
        Assert.Equal(90.0, trj.PosRefDeg, 3);
        Assert.Equal(89.85, trj.PosDeg, 3);
        Assert.Equal(0.15, trj.PosErrorDeg, 3);
        Assert.Equal(180.0, trj.VelRefRpm, 2);
        Assert.Equal(178.5, trj.VelRpm, 2);
        Assert.Equal(4, trj.Sector);
        Assert.Equal(10, trj.HiLoCode);
        Assert.Equal(28.5, trj.DutyPct, 2);

        string focFrame = EscProtocol.WrapFrame("FOC,2000,10,2,180000,12,5,-320,-315,20,185,1");
        Assert.True(EscProtocol.TryParseFoc(focFrame.AsSpan(), out FocFrame foc));
        Assert.Equal(FocState.ClosedPos, foc.State);
        Assert.Equal(FocSensorMode.Mt6701, foc.SensorMode);
        Assert.True(foc.ObsLocked);

        var posResp = EscProtocol.ParseResponse(EscProtocol.WrapFrame("OK,POS_INFO,90120,90000,-120,6000,45000,150,1500").AsSpan());
        Assert.True(EscProtocol.TryParsePosInfo(posResp, out PosInfoSnapshot pos));
        Assert.Equal(90.12, pos.PosDeg, 3);
        Assert.Equal(90.0, pos.TargetDeg, 3);
        Assert.Equal(-0.12, pos.ErrorDeg, 3);
        Assert.Equal(6000, pos.KpMrpmDeg);
        Assert.Equal(45000, pos.KiMrpmDegs);
        Assert.Equal(150, pos.KdMilli);
        Assert.Equal(1500, pos.MaxRpm);

        var homeResp = EscProtocol.ParseResponse(EscProtocol.WrapFrame("OK,HOME_INFO,1,123450,2").AsSpan());
        Assert.True(EscProtocol.TryParseHomeInfo(homeResp, out HomeInfoSnapshot home));
        Assert.True(home.HomeCalibrated);
        Assert.Equal(123.45, home.HomeDeg, 3);
        Assert.Equal(2, home.BootSongId);

        var cogResp = EscProtocol.ParseResponse(EscProtocol.WrapFrame("OK,COG_INFO,1,1,308,130,100").AsSpan());
        Assert.True(EscProtocol.TryParseCogInfo(cogResp, out CogInfoSnapshot cog));
        Assert.True(cog.Valid);
        Assert.True(cog.Enabled);
        Assert.Equal(308, cog.PeakMa);
        Assert.Equal(130, cog.RmsMa);
        Assert.Equal(100, cog.ProgressPct);

        var binResp = EscProtocol.ParseResponse(EscProtocol.WrapFrame("OK,COG_BIN,16,10,-20,30,-40,50,-60,70,-80").AsSpan());
        Assert.True(EscProtocol.TryParseCogBin(binResp, out int startBin, out short[] values));
        Assert.Equal(16, startBin);
        Assert.Equal(8, values.Length);
        Assert.Equal(-80, values[7]);
    }

    [Fact]
    public void TrajectoryMetrics_Computes_Tracking_IdStep_And_CoggingHarmonics_Correctly()
    {
        // 1) Trajectory tracking + 6-step sector transition count
        var frames = new List<TrajectoryFrame>
        {
            new(0,    0,     0,    0,    0,   0, 100, 1, 2, 100),
            new(5,    10000, 9000, 1000, 900, 0, 200, 2, 2, 120),
            new(10,   20000, 18000,1000, 950, 0, 220, 3, 2, 125),
            new(15,   30000, 29500,0,    20,  0, 150, 3, 2, 80),
        };
        TrajectorySummary sum = TrajectoryMetrics.ComputeTrackingSummary(frames);
        Assert.Equal(4, sum.SampleCount);
        Assert.Equal(2.0, sum.MaxPosErrorDeg, 3);
        Assert.Equal(0.5, sum.FinalPosErrorDeg, 3);
        Assert.True(sum.RmsPosErrorDeg > 1.0 && sum.RmsPosErrorDeg < 1.3);
        Assert.Equal(2, sum.SectorTransitions);

        // Empty input safe
        TrajectorySummary empty = TrajectoryMetrics.ComputeTrackingSummary([]);
        Assert.Equal(0, empty.SampleCount);

        // 2) Id square wave 16 kHz step response: first-order tau = 0.60 ms -> t_r(10->90%) = ln(9)*0.60 = 1.318 ms
        const double fs = 16000.0;
        const double tau = 0.00060;
        var stepSamples = new ScopeSample[512];
        for (int i = 0; i < 512; i++)
        {
            int idRefMa = i >= 16 && i < 176 ? 1500 : 0;
            double idA = 0.0;
            if (i >= 16 && i < 176)
            {
                double t = (i - 16) / fs;
                idA = 1.5 * (1.0 - Math.Exp(-t / tau));
            }
            stepSamples[i] = new ScopeSample(i, 0, 0, 0, (int)Math.Round(idA * 1000.0), 0, 400, 0, 0, 12000, idRefMa);
        }
        IdStepResult stepRes = TrajectoryMetrics.ComputeIdStepMetrics(stepSamples, fs);
        Assert.True(stepRes.Valid);
        Assert.InRange(stepRes.RiseTimeMs, 1.15, 1.50);
        Assert.InRange(stepRes.OvershootPct, 0.0, 2.0);

        // 3) 256-bin spatial FFT detects 14th (148 mA) and 12th (79 mA) harmonics of 12N14P A2212
        var lut = new short[256];
        for (int b = 0; b < 256; b++)
        {
            double th = 2.0 * Math.PI * b / 256.0;
            lut[b] = (short)Math.Round(148.0 * Math.Sin(14.0 * th) + 79.0 * Math.Cos(12.0 * th));
        }
        CoggingHarmonicResult harm = TrajectoryMetrics.ComputeCoggingHarmonics(lut);
        Assert.Equal(14, harm.DominantOrder);
        Assert.InRange(harm.DominantAmpMa, 145.0, 151.0);
        Assert.InRange(harm.Order12Ma, 76.0, 82.0);
    }

    [Fact]
    public void ScopeFftAnalyzer_Computes_Fundamental_And_Thd_Accurately()
    {
        const int n = 512;
        const double fs = 16000.0;
        double[] sig = new double[n];
        for (int i = 0; i < n; i++)
        {
            double t = i / fs;
            sig[i] = 1.0 * Math.Sin(2.0 * Math.PI * 312.5 * t)
                   + 0.05 * Math.Sin(2.0 * Math.PI * 5.0 * 312.5 * t)
                   + 0.03 * Math.Sin(2.0 * Math.PI * 7.0 * 312.5 * t);
        }
        ScopeFftResult fft = ScopeFftAnalyzer.ComputeHannFftThd(sig, fs);
        Assert.InRange(fft.F1Hz, 300.0, 325.0);
        Assert.InRange(fft.H5Pct, 4.0, 6.0);
        Assert.InRange(fft.H7Pct, 2.0, 4.0);
        Assert.InRange(fft.ThdPct, 5.0, 7.0);
    }

    private static void AssertPayload(string expectedPayload, string wrappedFrame)
    {
        Assert.True(EscProtocol.TryVerifyFrame(wrappedFrame.AsSpan(), out string actual));
        Assert.Equal(expectedPayload, actual);
    }
}

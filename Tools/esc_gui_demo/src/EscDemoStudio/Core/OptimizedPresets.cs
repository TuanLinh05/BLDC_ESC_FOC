namespace EscDemoStudio.Core;

public static class OptimizedPresets
{
    // A2212 1000KV FOC v3.9.1-foc-f401 real bench defaults (esc_foc_params_default_a2212)
    public const int FocPolePairs = 7;
    public const int FocDefaultRsMohm = 105;
    public const int FocDefaultLsUh = 25;
    public const int FocDefaultFluxUwb = 895;
    public const int FocCurrBwHz = 350;
    public const int FocIqMaxMa = 6000;
    public const int FocObsBwRads = 2000;
    public const int FocSpdKpUaPerRpm = 2000;
    public const int FocSpdKiUaPerRpms = 12000;
    public const int FocSlewRpmS = 6000;
    public const int FocFwMaxMa = 0;
    public const int FocRegenStartMv = 12800;
    public const int FocRegenMaxMv = 13600;
    public const bool FocFlyEn = true;
    public const int FocDobBwHz = 15;
    public const int FocJ0p1Ukgm2 = 45;
    public const int FocModMaxPm = 900;
    public const int FocDeadtimePm = 12;
    public const int FocH6KrMohm = 700;
    public const bool FocDelayCompEn = true;

    // Position PID v3.9 real COM23 bench defaults
    public const int PosKpMrpmDeg = 6000;
    public const int PosKiMrpmDegs = 45000;
    public const int PosKdMilli = 150;
    public const int PosMaxRpm = 1500;

    // Drive defaults & quick chips
    public const int FocDefaultRpm = 2000;
    public const int FocDefaultIqMa = 1000;
    public const int FocDefaultOpenVqMv = 450;
    public const int FocDefaultOpenErpm = 2400;
    public const int FocDefaultPosDeg = 90;

    public static readonly int[] FocRpmPresetsSensorless = [1000, 2500, 4000, 6000];
    public static readonly int[] FocRpmPresetsEnc = [60, 300, 1000, 3000];
    public static readonly int[] FocIqPresetsMa = [500, 1000, 1800, 2500];
    public static readonly int[] FocPosPresetsDeg = [0, 90, 180, 270];
    public static readonly int[] FocOpenPresetsErpm = [1200, 2400, 4200, 7000];
    public static readonly int[] DialDemoSequenceDeg = [0, 90, 180, 270, 0];

    public sealed record ObserverChoice(string Label, FocSensorMode Mode);
    public sealed record ChimeSongChoice(string Label, int SongId);
    public sealed record TrajectoryProfileChoice(string Label, TrajectoryType Type);

    public static readonly IReadOnlyList<ObserverChoice> FocObserverChoices =
    [
        new("Encoder MT6701 (I2C1)", FocSensorMode.Mt6701),
        new("Hybrid (SMO + Ortega)", FocSensorMode.Hybrid),
        new("SMO (Sliding-Mode)", FocSensorMode.Smo),
        new("Ortega Flux Observer", FocSensorMode.Observer),
    ];

    public static readonly IReadOnlyList<ChimeSongChoice> ChimeSongs =
    [
        new("0 - Startup Fanfare (1.1s)", 0),
        new("1 - Mario Overworld (2.2s)", 1),
        new("2 - Nokia Gran Vals (3.2s)", 2),
        new("3 - Imperial March (4.0s)", 3),
    ];

    public static readonly IReadOnlyList<ChimeSongChoice> BootSongChoices =
    [
        new("Tắt nhạc khi cấp 12V", -1),
        new("0 - Startup Fanfare", 0),
        new("1 - Mario Intro (Mặc định)", 1),
        new("2 - Nokia Tune", 2),
        new("3 - Imperial March", 3),
    ];

    public static readonly IReadOnlyList<TrajectoryProfileChoice> TrajectoryProfiles =
    [
        new("Hình thang (Trapezoid)", TrajectoryType.Trapezoid),
        new("Hình sin (Sinusoid)", TrajectoryType.Sinusoid),
        new("Bước nhảy (Step)", TrajectoryType.Step),
    ];

    public static IReadOnlyList<string> BuildOptimizedFocFrames(
        int rsMohm,
        int lsUh,
        int fluxUwb,
        bool includeCfg = true)
    {
        var frames = new List<string>(6);
        if (includeCfg)
        {
            int rsSafe = Math.Clamp(rsMohm, 10, 20000);
            int lsSafe = Math.Clamp(lsUh, 3, 50000);
            int flSafe = Math.Clamp(fluxUwb, 50, 200000);
            frames.Add(EscProtocol.BuildFocCfg(
                FocPolePairs,
                rsSafe,
                lsSafe,
                flSafe,
                FocCurrBwHz,
                FocIqMaxMa,
                FocObsBwRads));
        }
        frames.Add(EscProtocol.BuildFocPi(FocSpdKpUaPerRpm, FocSpdKiUaPerRpms));
        frames.Add(EscProtocol.BuildFocAdv(FocSlewRpmS, FocFwMaxMa, FocRegenStartMv, FocRegenMaxMv, FocFlyEn));
        frames.Add(EscProtocol.BuildFocV4(FocDobBwHz, FocJ0p1Ukgm2, FocModMaxPm));
        frames.Add(EscProtocol.BuildFocV5(FocDeadtimePm, FocH6KrMohm, FocDelayCompEn));
        frames.Add(EscProtocol.BuildFocPosCfg(PosKpMrpmDeg, PosKiMrpmDegs, PosKdMilli, PosMaxRpm));
        return frames;
    }
}

namespace EscStudio.Core;

public static class OptimizedPresets
{
    // A2212 1000KV 6-Step Sensorless IMC preset
    public const int Step6PolePairs = 7;
    public const int Step6AlignDutyPm = 75;
    public const int Step6AlignMs = 250;
    public const int Step6RampDutyPm = 90;
    public const int Step6RampStartUs = 13000;
    public const int Step6RampEndUs = 1400;
    public const int Step6BlankingPct = 10;
    public const int Step6ZcdFilter = 2;
    public const int Step6AdvanceDeg = 10;
    public const int Step6KpMilli = 28;
    public const int Step6KiMilli = 145;
    public const int Step6DefaultRpm = 2500;
    public const int Step6DefaultDutyPm = 180;

    public static readonly int[] Step6RpmPresets = [1800, 2500, 3500, 4500];
    public static readonly int[] Step6DutyPresetsPm = [120, 180, 240, 320];

    // A2212 1000KV FOC v3.5 SVPWM preset
    public const int FocPolePairs = 7;
    public const int FocDefaultRsMohm = 105;
    public const int FocDefaultLsUh = 25;
    public const int FocDefaultFluxUwb = 895;
    public const int FocCurrBwHz = 250;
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
    public const int FocDefaultRpm = 2500;
    public const int FocDefaultIqMa = 1000;

    public static readonly int[] FocRpmPresets = [1000, 2500, 4000, 6000];
    public static readonly int[] FocIqPresetsMa = [500, 1000, 1800, 2500];

    public sealed record ObserverChoice(string Label, FocSensorMode Mode);

    public static readonly IReadOnlyList<ObserverChoice> FocObserverChoices =
    [
        new("Hybrid (SMO + Ortega)", FocSensorMode.Hybrid),
        new("SMO (Sliding-Mode)", FocSensorMode.Smo),
        new("Ortega Flux Observer", FocSensorMode.Observer),
        new("Encoder MT6701 (I2C1)", FocSensorMode.Mt6701),
    ];

    public static IReadOnlyList<string> BuildOptimized6StepFrames() =>
    [
        EscProtocol.BuildSlCfg(
            Step6PolePairs,
            Step6AlignDutyPm,
            Step6AlignMs,
            Step6RampDutyPm,
            Step6RampStartUs,
            Step6RampEndUs,
            Step6BlankingPct,
            Step6ZcdFilter,
            Step6AdvanceDeg),
        EscProtocol.BuildSlPi(Step6KpMilli, Step6KiMilli),
    ];

    public static IReadOnlyList<string> BuildOptimizedFocFrames(
        int rsMohm,
        int lsUh,
        int fluxUwb,
        bool includeCfg = true)
    {
        var frames = new List<string>(5);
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
        return frames;
    }
}

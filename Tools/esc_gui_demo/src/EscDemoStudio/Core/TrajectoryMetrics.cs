using System.Numerics;

namespace EscDemoStudio.Core;

public readonly record struct TrajectorySummary(
    int SampleCount,
    double RmsPosErrorDeg,
    double MaxPosErrorDeg,
    double FinalPosErrorDeg,
    double RmsVelErrorRpm,
    double PeakIqA,
    int SectorTransitions);

public readonly record struct IdStepResult(
    bool Valid,
    double StepAmpA,
    double RiseTimeMs,
    double OvershootPct,
    double PeakIdA);

public readonly record struct CoggingHarmonicResult(
    int DominantOrder,
    double DominantAmpMa,
    double Order12Ma,
    double Order14Ma,
    double Order28Ma,
    double Order36Ma);

public static class TrajectoryMetrics
{
    public static TrajectorySummary ComputeTrackingSummary(IReadOnlyList<TrajectoryFrame> frames)
    {
        int n = frames.Count;
        if (n == 0)
        {
            return new TrajectorySummary(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0);
        }

        double posErrSq = 0.0;
        double velErrSq = 0.0;
        double maxPosErr = 0.0;
        double peakIq = 0.0;
        int transitions = 0;
        int prevSec = frames[0].Sector;

        for (int i = 0; i < n; i++)
        {
            TrajectoryFrame f = frames[i];
            double ePos = f.PosErrorDeg;
            double absPos = Math.Abs(ePos);
            posErrSq += ePos * ePos;
            if (absPos > maxPosErr)
            {
                maxPosErr = absPos;
            }

            double eVel = f.VelRefRpm - f.VelRpm;
            velErrSq += eVel * eVel;

            double iqA = Math.Abs(f.IqMa * 0.001);
            if (iqA > peakIq)
            {
                peakIq = iqA;
            }

            if (i > 0 && f.Sector != prevSec)
            {
                transitions++;
                prevSec = f.Sector;
            }
        }

        double finalErr = Math.Abs(frames[^1].PosErrorDeg);
        return new TrajectorySummary(
            SampleCount: n,
            RmsPosErrorDeg: Math.Sqrt(posErrSq / n),
            MaxPosErrorDeg: maxPosErr,
            FinalPosErrorDeg: finalErr,
            RmsVelErrorRpm: Math.Sqrt(velErrSq / n),
            PeakIqA: peakIq,
            SectorTransitions: transitions);
    }

    public static IdStepResult ComputeIdStepMetrics(IReadOnlyList<ScopeSample> samples, double fsHz)
    {
        int n = samples.Count;
        if (n < 16 || fsHz <= 0.0)
        {
            return new IdStepResult(false, 0.0, 0.0, 0.0, 0.0);
        }

        // In ESC_FOC_ID_SQUARE, ScopeSample.Rpm carries i_d_ref_ma (0 <-> +amp_ma).
        int maxRefMa = 0;
        for (int i = 0; i < n; i++)
        {
            if (samples[i].Rpm > maxRefMa)
            {
                maxRefMa = samples[i].Rpm;
            }
        }
        if (maxRefMa < 100)
        {
            return new IdStepResult(false, 0.0, 0.0, 0.0, 0.0);
        }

        int thresholdRef = maxRefMa / 2;
        int riseStart = -1;
        for (int i = 1; i < n; i++)
        {
            if (samples[i - 1].Rpm < thresholdRef && samples[i].Rpm >= thresholdRef)
            {
                riseStart = i;
                break;
            }
        }
        if (riseStart < 0 && samples[0].Rpm >= thresholdRef)
        {
            // Triggered right on the rising edge (sample 0 is already HIGH).
            riseStart = 0;
        }
        if (riseStart < 0)
        {
            return new IdStepResult(false, 0.0, 0.0, 0.0, 0.0);
        }

        int highEnd = n - 1;
        for (int i = riseStart + 1; i < n; i++)
        {
            if (samples[i].Rpm < thresholdRef)
            {
                highEnd = i - 1;
                break;
            }
        }
        if (highEnd - riseStart < 4)
        {
            return new IdStepResult(false, 0.0, 0.0, 0.0, 0.0);
        }

        double ampA = maxRefMa * 0.001;
        double low10 = 0.10 * ampA;
        double high90 = 0.90 * ampA;
        double t10 = -1.0;
        double t90 = -1.0;
        double peakIdA = 0.0;

        for (int i = riseStart; i <= highEnd; i++)
        {
            double idA = samples[i].IdMa * 0.001;
            if (idA > peakIdA)
            {
                peakIdA = idA;
            }
            if (t10 < 0.0 && idA >= low10)
            {
                t10 = InterpolateCrossing(samples, i, riseStart, low10);
            }
            if (t90 < 0.0 && idA >= high90)
            {
                t90 = InterpolateCrossing(samples, i, riseStart, high90);
            }
        }

        if (t10 < 0.0 || t90 < 0.0 || t90 < t10)
        {
            return new IdStepResult(false, ampA, 0.0, 0.0, peakIdA);
        }

        double riseMs = (t90 - t10) * (1000.0 / fsHz);
        double overshootPct = Math.Max(0.0, (peakIdA - ampA) / ampA * 100.0);
        return new IdStepResult(true, ampA, riseMs, overshootPct, peakIdA);
    }

    public static CoggingHarmonicResult ComputeCoggingHarmonics(ReadOnlySpan<short> lutMa)
    {
        int n = lutMa.Length;
        if (n < 32)
        {
            return new CoggingHarmonicResult(0, 0.0, 0.0, 0.0, 0.0, 0.0);
        }

        int m = 1;
        while (m < n)
        {
            m <<= 1;
        }
        var buf = new Complex[m];
        double mean = 0.0;
        for (int i = 0; i < n; i++)
        {
            mean += lutMa[i];
        }
        mean /= n;
        for (int i = 0; i < n; i++)
        {
            buf[i] = new Complex(lutMa[i] - mean, 0.0);
        }

        ScopeFftAnalyzer.Radix2Fft(buf);

        double scale = 2.0 / n;
        int maxOrder = Math.Min(48, m / 2 - 1);
        int domOrder = 0;
        double domAmp = 0.0;
        for (int k = 1; k <= maxOrder; k++)
        {
            double amp = buf[k].Magnitude * scale;
            if (amp > domAmp)
            {
                domAmp = amp;
                domOrder = k;
            }
        }

        double AmpAt(int order) => order <= maxOrder ? buf[order].Magnitude * scale : 0.0;
        return new CoggingHarmonicResult(
            DominantOrder: domOrder,
            DominantAmpMa: domAmp,
            Order12Ma: AmpAt(12),
            Order14Ma: AmpAt(14),
            Order28Ma: AmpAt(28),
            Order36Ma: AmpAt(36));
    }

    private static double InterpolateCrossing(IReadOnlyList<ScopeSample> samples, int idx, int start, double levelA)
    {
        if (idx <= start)
        {
            return idx;
        }
        double y0 = samples[idx - 1].IdMa * 0.001;
        double y1 = samples[idx].IdMa * 0.001;
        double dy = y1 - y0;
        if (Math.Abs(dy) < 1e-9)
        {
            return idx;
        }
        double frac = Math.Clamp((levelA - y0) / dy, 0.0, 1.0);
        return (idx - 1) + frac;
    }
}

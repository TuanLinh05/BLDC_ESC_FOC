using System.Numerics;

namespace EscStudio.Core;

public readonly record struct ScopeFftResult(
    double[] FreqsKhz,
    double[] MagA,
    double F1Hz,
    double ThdPct,
    double H5Pct,
    double H7Pct);

public static class ScopeFftAnalyzer
{
    public static ScopeFftResult ComputeHannFftThd(ReadOnlySpan<double> iuAmps, double fsHz)
    {
        int n = iuAmps.Length;
        if (n < 32 || fsHz <= 0.0)
        {
            return new ScopeFftResult([0.0], [0.0], 0.0, 0.0, 0.0, 0.0);
        }

        double mean = 0.0;
        for (int i = 0; i < n; i++)
        {
            mean += iuAmps[i];
        }
        mean /= n;

        int m = 1;
        while (m < n)
        {
            m <<= 1;
        }
        // Compute direct radix-2 FFT when n is power of 2 (512); otherwise zero-pad cleanly.
        var buf = new Complex[m];
        double cg = 0.0;
        double denom = Math.Max(1, n - 1);
        for (int i = 0; i < n; i++)
        {
            double win = 0.5 * (1.0 - Math.Cos(2.0 * Math.PI * i / denom));
            cg += win;
            buf[i] = new Complex((iuAmps[i] - mean) * win, 0.0);
        }
        cg /= n;
        double norm = Math.Max(1e-9, n * cg * 0.5);

        Radix2Fft(buf);

        int half = (m / 2) + 1;
        var freqsKhz = new double[half];
        var magA = new double[half];
        double df = fsHz / m;
        double maxPeak = 0.0;
        int f1Idx = 2;

        for (int k = 0; k < half; k++)
        {
            freqsKhz[k] = (k * df) / 1000.0;
            magA[k] = buf[k].Magnitude / norm;
            if (k >= 2 && magA[k] > maxPeak)
            {
                maxPeak = magA[k];
                f1Idx = k;
            }
        }

        if (half <= 4 || maxPeak < 1e-4)
        {
            return new ScopeFftResult(freqsKhz, magA, 0.0, 0.0, 0.0, 0.0);
        }

        double f1Hz = f1Idx * df;

        double BandRms(double centerHz)
        {
            int c = (int)Math.Round(centerHz / df);
            if (c < 2 || c >= magA.Length - 1)
            {
                return 0.0;
            }
            int a = Math.Max(1, c - 2);
            int b = Math.Min(magA.Length, c + 3);
            double sum = 0.0;
            for (int k = a; k < b; k++)
            {
                sum += magA[k] * magA[k];
            }
            return Math.Sqrt(sum);
        }

        double p1 = BandRms(f1Hz);
        if (p1 < 1e-6)
        {
            return new ScopeFftResult(freqsKhz, magA, f1Hz, 0.0, 0.0, 0.0);
        }

        double hSq = 0.0;
        double h5Pct = 0.0;
        double h7Pct = 0.0;
        int maxH = Math.Min(13, (int)((fsHz * 0.48) / Math.Max(f1Hz, 1.0)));
        for (int k = 2; k <= maxH; k++)
        {
            double pk = BandRms(k * f1Hz);
            hSq += pk * pk;
            if (k == 5)
            {
                h5Pct = pk / p1 * 100.0;
            }
            else if (k == 7)
            {
                h7Pct = pk / p1 * 100.0;
            }
        }

        double thdPct = Math.Sqrt(hSq) / p1 * 100.0;
        return new ScopeFftResult(freqsKhz, magA, f1Hz, thdPct, h5Pct, h7Pct);
    }

    private static void Radix2Fft(Complex[] data)
    {
        int n = data.Length;
        for (int i = 1, j = 0; i < n; i++)
        {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1)
            {
                j ^= bit;
            }
            j ^= bit;
            if (i < j)
            {
                (data[i], data[j]) = (data[j], data[i]);
            }
        }

        for (int len = 2; len <= n; len <<= 1)
        {
            double ang = -2.0 * Math.PI / len;
            var wlen = new Complex(Math.Cos(ang), Math.Sin(ang));
            for (int i = 0; i < n; i += len)
            {
                var w = Complex.One;
                int half = len >> 1;
                for (int j = 0; j < half; j++)
                {
                    Complex u = data[i + j];
                    Complex v = data[i + j + half] * w;
                    data[i + j] = u + v;
                    data[i + j + half] = u - v;
                    w *= wlen;
                }
            }
        }
    }
}

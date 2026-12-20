using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Media.Immutable;

namespace EscDemoStudio.Controls;

public sealed record PlotSeriesData(
    double[] X,
    double[] Y,
    double[]? YRef,
    double MinSpan,
    bool FloorZero,
    Color PrimaryColor,
    Color? RefColor,
    string PrimaryLabel,
    string? RefLabel,
    string XLabel,
    string YLabel,
    double? FixedXMax = null);

public sealed class SeparatedPlotControl : Control
{
    public static readonly StyledProperty<PlotSeriesData?> SeriesProperty =
        AvaloniaProperty.Register<SeparatedPlotControl, PlotSeriesData?>(nameof(Series));

    public static readonly StyledProperty<bool> IsDarkThemeProperty =
        AvaloniaProperty.Register<SeparatedPlotControl, bool>(nameof(IsDarkTheme));

    private static readonly Typeface AxisTypeface = new("Segoe UI, Inter, Arial, sans-serif");
    private static readonly Typeface MonoTypeface = new("Cascadia Code, Consolas, monospace");

    private static readonly ImmutableDashStyle ZeroDotStyle = new([1.5, 3.0], 0.0);
    private static readonly ImmutableDashStyle RefDashStyle = new([4.0, 3.0], 0.0);

    private static readonly IImmutableBrush MutedTextLight = new ImmutableSolidColorBrush(Color.Parse("#475569"));
    private static readonly IImmutableBrush LegendBgLight = new ImmutableSolidColorBrush(Color.FromArgb(236, 255, 255, 255));
    private static readonly IPen GridPenLight = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#E2E8F0")), 1.0);
    private static readonly IPen AxisPenLight = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#94A3B8")), 1.0);
    private static readonly IPen ZeroPenLight = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#CBD5E1")), 1.0, ZeroDotStyle);
    private static readonly IPen LegendBorderPenLight = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#CBD5E1")), 1.0);

    private static readonly IImmutableBrush MutedTextDark = new ImmutableSolidColorBrush(Color.Parse("#CBD5E1"));
    private static readonly IImmutableBrush LegendBgDark = new ImmutableSolidColorBrush(Color.FromArgb(230, 15, 23, 42));
    private static readonly IPen GridPenDark = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#334155")), 1.0);
    private static readonly IPen AxisPenDark = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#64748B")), 1.0);
    private static readonly IPen ZeroPenDark = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#475569")), 1.0, ZeroDotStyle);
    private static readonly IPen LegendBorderPenDark = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#475569")), 1.0);

    // Cached series brushes/pens to avoid per-frame allocations in Render()
    private Color _cachedPrimaryColor;
    private IImmutableBrush? _cachedPrimaryBrush;
    private IImmutableBrush? _cachedFillBrush;
    private IPen? _cachedPrimaryPen;
    private Color? _cachedRefColor;
    private IPen? _cachedRefPen;

    static SeparatedPlotControl()
    {
        AffectsRender<SeparatedPlotControl>(SeriesProperty, IsDarkThemeProperty);
    }

    public PlotSeriesData? Series
    {
        get => GetValue(SeriesProperty);
        set => SetValue(SeriesProperty, value);
    }

    public bool IsDarkTheme
    {
        get => GetValue(IsDarkThemeProperty);
        set => SetValue(IsDarkThemeProperty, value);
    }

    private void EnsureSeriesBrushes(PlotSeriesData data)
    {
        if (_cachedPrimaryPen is null || _cachedPrimaryColor != data.PrimaryColor)
        {
            _cachedPrimaryColor = data.PrimaryColor;
            _cachedPrimaryBrush = new ImmutableSolidColorBrush(data.PrimaryColor);
            _cachedFillBrush = new ImmutableSolidColorBrush(Color.FromArgb(24, data.PrimaryColor.R, data.PrimaryColor.G, data.PrimaryColor.B));
            _cachedPrimaryPen = new ImmutablePen(_cachedPrimaryBrush, 2.0, lineJoin: PenLineJoin.Round);
        }
        if (data.RefColor is Color rc)
        {
            if (_cachedRefPen is null || _cachedRefColor != rc)
            {
                _cachedRefColor = rc;
                _cachedRefPen = new ImmutablePen(new ImmutableSolidColorBrush(rc), 1.5, dashStyle: RefDashStyle);
            }
        }
    }

    public override void Render(DrawingContext context)
    {
        Rect bounds = Bounds;
        if (bounds.Width < 40 || bounds.Height < 40)
        {
            return;
        }

        const double padLeft = 48.0;
        const double padRight = 10.0;
        const double padTop = 8.0;
        const double padBottom = 28.0;

        var plotRect = new Rect(
            padLeft,
            padTop,
            Math.Max(10.0, bounds.Width - padLeft - padRight),
            Math.Max(10.0, bounds.Height - padTop - padBottom));

        bool dark = IsDarkTheme;
        IPen gridPen = dark ? GridPenDark : GridPenLight;
        IPen axisPen = dark ? AxisPenDark : AxisPenLight;
        IPen zeroPen = dark ? ZeroPenDark : ZeroPenLight;
        IPen legendBorderPen = dark ? LegendBorderPenDark : LegendBorderPenLight;
        IBrush mutedBrush = dark ? MutedTextDark : MutedTextLight;
        IBrush legendBg = dark ? LegendBgDark : LegendBgLight;

        PlotSeriesData? data = Series;
        (double xMin, double xMax, double yMin, double yMax) = ComputeBounds(data);

        const int yTicks = 4;
        for (int i = 0; i <= yTicks; i++)
        {
            double frac = i / (double)yTicks;
            double val = yMin + (yMax - yMin) * (1.0 - frac);
            double py = plotRect.Top + frac * plotRect.Height;
            context.DrawLine(gridPen, new Point(plotRect.Left, py), new Point(plotRect.Right, py));

            string lbl = FormatTick(val, yMax - yMin);
            var ft = CreateFormattedText(lbl, 10.0, mutedBrush, MonoTypeface);
            context.DrawText(ft, new Point(Math.Max(2.0, plotRect.Left - ft.Width - 6.0), py - ft.Height * 0.5));
        }

        const int xTicks = 4;
        for (int i = 0; i <= xTicks; i++)
        {
            double frac = i / (double)xTicks;
            double val = xMin + (xMax - xMin) * frac;
            double px = plotRect.Left + frac * plotRect.Width;
            context.DrawLine(gridPen, new Point(px, plotRect.Top), new Point(px, plotRect.Bottom));

            string lbl = FormatTick(val, xMax - xMin);
            var ft = CreateFormattedText(lbl, 10.0, mutedBrush, MonoTypeface);
            double tx = Math.Clamp(px - ft.Width * 0.5, plotRect.Left, plotRect.Right - ft.Width);
            context.DrawText(ft, new Point(tx, plotRect.Bottom + 3.0));
        }

        // Subtle zero baseline for signed waveforms (error, Iq, cogging torque)
        if (yMin < 0.0 && yMax > 0.0)
        {
            double pyZero = MapY(0.0, yMin, yMax, plotRect);
            context.DrawLine(zeroPen, new Point(plotRect.Left, pyZero), new Point(plotRect.Right, pyZero));
        }

        context.DrawLine(axisPen, plotRect.TopLeft, plotRect.BottomLeft);
        context.DrawLine(axisPen, plotRect.BottomLeft, plotRect.BottomRight);

        string xCaption = data?.XLabel ?? "Thời gian (s)";
        var xFt = CreateFormattedText(xCaption, 10.0, mutedBrush, AxisTypeface);
        context.DrawText(xFt, new Point(plotRect.Left + (plotRect.Width - xFt.Width) * 0.5, bounds.Height - xFt.Height - 1.0));

        if (data is not null)
        {
            EnsureSeriesBrushes(data);
            if (data.X.Length >= 2 && data.Y.Length == data.X.Length)
            {
                using (context.PushClip(plotRect))
                {
                    DrawSeries(context, plotRect, data, xMin, xMax, yMin, yMax);
                }
            }
            else if (data.X.Length == 1 && data.Y.Length == 1 && _cachedPrimaryBrush is not null)
            {
                double px = MapX(data.X[0], xMin, xMax, plotRect);
                double py = MapY(data.Y[0], yMin, yMax, plotRect);
                context.DrawEllipse(_cachedPrimaryBrush, null, new Point(px, py), 3.0, 3.0);
            }

            if (!string.IsNullOrEmpty(data.RefLabel) && _cachedPrimaryPen is not null && _cachedRefPen is not null)
            {
                DrawLegend(context, plotRect, data.PrimaryLabel, _cachedPrimaryPen, data.RefLabel, _cachedRefPen, legendBg, legendBorderPen, mutedBrush);
            }
        }
    }

    private void DrawSeries(
        DrawingContext context,
        Rect plotRect,
        PlotSeriesData data,
        double xMin,
        double xMax,
        double yMin,
        double yMax)
    {
        int n = data.X.Length;
        double yBase = MapY(Math.Clamp(0.0, yMin, yMax), yMin, yMax, plotRect);
        var fillGeom = new StreamGeometry();
        var lineGeom = new StreamGeometry();

        using (StreamGeometryContext fc = fillGeom.Open())
        using (StreamGeometryContext lc = lineGeom.Open())
        {
            double x0 = MapX(data.X[0], xMin, xMax, plotRect);
            double y0 = MapY(data.Y[0], yMin, yMax, plotRect);
            fc.BeginFigure(new Point(x0, yBase), isFilled: true);
            fc.LineTo(new Point(x0, y0));
            lc.BeginFigure(new Point(x0, y0), isFilled: false);

            for (int i = 1; i < n; i++)
            {
                double px = MapX(data.X[i], xMin, xMax, plotRect);
                double py = MapY(data.Y[i], yMin, yMax, plotRect);
                fc.LineTo(new Point(px, py));
                lc.LineTo(new Point(px, py));
            }

            double xn = MapX(data.X[n - 1], xMin, xMax, plotRect);
            fc.LineTo(new Point(xn, yBase));
            fc.EndFigure(isClosed: true);
            lc.EndFigure(isClosed: false);
        }

        context.DrawGeometry(_cachedFillBrush, null, fillGeom);
        context.DrawGeometry(null, _cachedPrimaryPen, lineGeom);

        if (data.YRef is double[] yRef && yRef.Length == n && _cachedRefPen is not null)
        {
            bool anyNonZero = false;
            for (int i = 0; i < n; i++)
            {
                if (Math.Abs(yRef[i]) > 1e-6)
                {
                    anyNonZero = true;
                    break;
                }
            }
            if (anyNonZero)
            {
                var refGeom = new StreamGeometry();
                using (StreamGeometryContext rc = refGeom.Open())
                {
                    rc.BeginFigure(new Point(MapX(data.X[0], xMin, xMax, plotRect), MapY(yRef[0], yMin, yMax, plotRect)), false);
                    for (int i = 1; i < n; i++)
                    {
                        rc.LineTo(new Point(MapX(data.X[i], xMin, xMax, plotRect), MapY(yRef[i], yMin, yMax, plotRect)));
                    }
                    rc.EndFigure(isClosed: false);
                }
                context.DrawGeometry(null, _cachedRefPen, refGeom);
            }
        }
    }

    private static void DrawLegend(
        DrawingContext context,
        Rect plotRect,
        string primaryLabel,
        IPen primaryPen,
        string refLabel,
        IPen refPen,
        IBrush bgBrush,
        IPen borderPen,
        IBrush textBrush)
    {
        var ft1 = CreateFormattedText(primaryLabel, 10.0, textBrush, AxisTypeface);
        var ft2 = CreateFormattedText(refLabel, 10.0, textBrush, AxisTypeface);
        double w = 22.0 + Math.Max(ft1.Width, ft2.Width) + 12.0;
        double h = ft1.Height + ft2.Height + 10.0;
        var box = new Rect(plotRect.Left + 6.0, plotRect.Top + 4.0, w, h);

        context.DrawRectangle(bgBrush, borderPen, box, 4.0, 4.0);

        double y1 = box.Top + 4.0 + ft1.Height * 0.5;
        context.DrawLine(primaryPen, new Point(box.Left + 6.0, y1), new Point(box.Left + 20.0, y1));
        context.DrawText(ft1, new Point(box.Left + 24.0, box.Top + 4.0));

        double y2Top = box.Top + 6.0 + ft1.Height;
        double y2 = y2Top + ft2.Height * 0.5;
        context.DrawLine(refPen, new Point(box.Left + 6.0, y2), new Point(box.Left + 20.0, y2));
        context.DrawText(ft2, new Point(box.Left + 24.0, y2Top));
    }

    private static (double XMin, double XMax, double YMin, double YMax) ComputeBounds(PlotSeriesData? data)
    {
        if (data is null || data.X.Length == 0 || data.Y.Length == 0)
        {
            return (0.0, data?.FixedXMax ?? 10.0, 0.0, data?.MinSpan ?? 1.0);
        }

        double xMin = data.X[0];
        double xMax = data.X[^1];
        if (data.FixedXMax is double fixedMax)
        {
            xMin = 0.0;
            xMax = fixedMax;
        }
        else if (xMax <= xMin)
        {
            xMax = xMin + 1.0;
        }

        double lo = double.PositiveInfinity;
        double hi = double.NegativeInfinity;
        foreach (double v in data.Y)
        {
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        if (data.YRef is double[] yRef && yRef.Length == data.Y.Length)
        {
            bool any = false;
            foreach (double v in yRef)
            {
                if (Math.Abs(v) > 1e-6)
                {
                    any = true;
                    break;
                }
            }
            if (any)
            {
                foreach (double v in yRef)
                {
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                }
            }
        }

        double span = hi - lo;
        double minSpan = Math.Max(0.1, data.MinSpan);
        double yMin;
        double yMax;
        if (span < minSpan)
        {
            double mid = 0.5 * (lo + hi);
            yMin = (data.FloorZero && mid < minSpan * 0.55) ? 0.0 : (mid - 0.5 * minSpan);
            yMax = yMin + minSpan;
        }
        else
        {
            double pad = span * 0.12;
            yMin = (data.FloorZero && lo >= 0.0) ? Math.Max(0.0, lo - pad) : (lo - pad);
            yMax = hi + pad;
        }
        return (xMin, xMax, yMin, yMax);
    }

    private static double MapX(double x, double xMin, double xMax, Rect plotRect)
    {
        double t = (x - xMin) / Math.Max(1e-9, xMax - xMin);
        return plotRect.Left + t * plotRect.Width;
    }

    private static double MapY(double y, double yMin, double yMax, Rect plotRect)
    {
        double t = (y - yMin) / Math.Max(1e-9, yMax - yMin);
        return plotRect.Bottom - t * plotRect.Height;
    }

    private static string FormatTick(double value, double span)
    {
        if (span >= 100.0)
        {
            return ((int)Math.Round(value)).ToString(CultureInfo.InvariantCulture);
        }
        if (span >= 5.0)
        {
            return value.ToString("0.0", CultureInfo.InvariantCulture);
        }
        return value.ToString("0.00", CultureInfo.InvariantCulture);
    }

    private static FormattedText CreateFormattedText(string text, double size, IBrush brush, Typeface typeface)
        => new(text, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, typeface, size, brush);
}

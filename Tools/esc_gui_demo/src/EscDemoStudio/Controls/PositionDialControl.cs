using System.Globalization;
using System.Windows.Input;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Immutable;

namespace EscDemoStudio.Controls;

/// <summary>
/// Interactive 360-degree CCW Protractor Dial mirroring the physical 3D-printed A2212 angle dial:
/// 0 deg = East (+X), 90 deg = North (+Y), 180 deg = West (-X), 270 deg = South (-Y).
/// </summary>
public sealed class PositionDialControl : Control
{
    public static readonly StyledProperty<double> ActualDegProperty =
        AvaloniaProperty.Register<PositionDialControl, double>(nameof(ActualDeg));

    public static readonly StyledProperty<double> TargetDegProperty =
        AvaloniaProperty.Register<PositionDialControl, double>(nameof(TargetDeg));

    public static readonly StyledProperty<bool> IsInteractiveProperty =
        AvaloniaProperty.Register<PositionDialControl, bool>(nameof(IsInteractive), defaultValue: true);

    public static readonly StyledProperty<ICommand?> AngleSelectedCommandProperty =
        AvaloniaProperty.Register<PositionDialControl, ICommand?>(nameof(AngleSelectedCommand));

    private static readonly Typeface LabelTypeface = new("Segoe UI, Inter, Arial, sans-serif", FontStyle.Normal, FontWeight.Bold);
    private static readonly Typeface MonoTypeface = new("Cascadia Code, Consolas, monospace", FontStyle.Normal, FontWeight.Bold);
    private static readonly Typeface SubTypeface = new("Segoe UI, Inter, Arial, sans-serif", FontStyle.Normal, FontWeight.SemiBold);

    private static readonly IImmutableBrush OuterRingFill = new ImmutableSolidColorBrush(Color.Parse("#F4F7FB"));
    private static readonly IImmutableBrush InnerFaceFill = new ImmutableSolidColorBrush(Color.Parse("#FFFFFF"));
    private static readonly IImmutableBrush HubFill = new ImmutableSolidColorBrush(Color.Parse("#0F172A"));
    private static readonly IImmutableBrush HubCapFill = new ImmutableSolidColorBrush(Color.Parse("#FFFFFF"));
    private static readonly IImmutableBrush PointerFill = new ImmutableSolidColorBrush(Color.Parse("#0047B3"));
    private static readonly IImmutableBrush PointerTailFill = new ImmutableSolidColorBrush(Color.Parse("#64748B"));
    private static readonly IImmutableBrush TargetBrush = new ImmutableSolidColorBrush(Color.Parse("#D97706"));
    private static readonly IImmutableBrush LabelPrimaryBrush = new ImmutableSolidColorBrush(Color.Parse("#0F172A"));
    private static readonly IImmutableBrush LabelMutedBrush = new ImmutableSolidColorBrush(Color.Parse("#475569"));
    private static readonly IImmutableBrush AccentSoftFill = new ImmutableSolidColorBrush(Color.Parse("#E6F0FF"));
    private static readonly ImmutableDashStyle TargetDashStyle = new([4.0, 3.0], 0.0);

    private static readonly IPen OuterRingPen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#CBD5E1")), 1.5);
    private static readonly IPen InnerFacePen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#DCE6F4")), 1.0);
    private static readonly IPen MajorTickPen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#0F172A")), 2.2, lineCap: PenLineCap.Round);
    private static readonly IPen MediumTickPen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#475569")), 1.4, lineCap: PenLineCap.Round);
    private static readonly IPen MinorTickPen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#94A3B8")), 1.0, lineCap: PenLineCap.Round);
    private static readonly IPen TargetDashPen = new ImmutablePen(TargetBrush, 1.8, dashStyle: TargetDashStyle, lineCap: PenLineCap.Round);
    private static readonly IPen PointerBorderPen = new ImmutablePen(new ImmutableSolidColorBrush(Color.Parse("#002B70")), 1.0, lineJoin: PenLineJoin.Round);

    private bool _dragging;

    static PositionDialControl()
    {
        AffectsRender<PositionDialControl>(ActualDegProperty, TargetDegProperty, IsInteractiveProperty);
    }

    public double ActualDeg
    {
        get => GetValue(ActualDegProperty);
        set => SetValue(ActualDegProperty, value);
    }

    public double TargetDeg
    {
        get => GetValue(TargetDegProperty);
        set => SetValue(TargetDegProperty, value);
    }

    public bool IsInteractive
    {
        get => GetValue(IsInteractiveProperty);
        set => SetValue(IsInteractiveProperty, value);
    }

    public ICommand? AngleSelectedCommand
    {
        get => GetValue(AngleSelectedCommandProperty);
        set => SetValue(AngleSelectedCommandProperty, value);
    }

    /// <summary>
    /// Converts a screen pointer point relative to the dial center into CCW mathematical degrees [0, 360).
    /// 0 = East, 90 = North, 180 = West, 270 = South.
    /// </summary>
    public static double ComputeCcwAngleDeg(Point pointer, Point center)
    {
        double dx = pointer.X - center.X;
        double dy = -(pointer.Y - center.Y); // Invert screen Y so +Y points North (90 deg)
        double deg = Math.Atan2(dy, dx) * (180.0 / Math.PI);
        if (deg < 0.0)
        {
            deg += 360.0;
        }
        return deg >= 359.5 ? 0.0 : deg;
    }

    public static double Wrap360(double deg)
    {
        double m = deg % 360.0;
        return m < 0.0 ? m + 360.0 : m;
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        if (!IsInteractive || !e.GetCurrentPoint(this).Properties.IsLeftButtonPressed)
        {
            return;
        }
        _dragging = true;
        e.Pointer.Capture(this);
        DispatchAngleFromPointer(e.GetPosition(this), snap5: e.KeyModifiers.HasFlag(KeyModifiers.Shift));
        e.Handled = true;
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        if (!_dragging || !IsInteractive)
        {
            return;
        }
        DispatchAngleFromPointer(e.GetPosition(this), snap5: e.KeyModifiers.HasFlag(KeyModifiers.Shift));
        e.Handled = true;
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_dragging)
        {
            _dragging = false;
            e.Pointer.Capture(null);
            e.Handled = true;
        }
    }

    private void DispatchAngleFromPointer(Point pos, bool snap5)
    {
        var center = new Point(Bounds.Width * 0.5, Bounds.Height * 0.5);
        double dist = double.Hypot(pos.X - center.X, pos.Y - center.Y);
        if (dist < 10.0)
        {
            return;
        }
        double deg = ComputeCcwAngleDeg(pos, center);
        double snapped = snap5 ? Math.Round(deg / 5.0) * 5.0 : Math.Round(deg);
        if (snapped >= 360.0)
        {
            snapped = 0.0;
        }
        ICommand? cmd = AngleSelectedCommand;
        if (cmd is not null && cmd.CanExecute(snapped))
        {
            cmd.Execute(snapped);
        }
    }

    public override void Render(DrawingContext context)
    {
        Rect bounds = Bounds;
        double size = Math.Min(bounds.Width, bounds.Height);
        if (size < 80.0)
        {
            return;
        }

        double cx = bounds.Width * 0.5;
        double cy = bounds.Height * 0.5;
        var center = new Point(cx, cy);
        double rOuter = size * 0.46;
        double rInner = rOuter * 0.61;
        double rTickOuter = rOuter * 0.96;

        // Protractor ring body & inner motor face
        context.DrawEllipse(OuterRingFill, OuterRingPen, center, rOuter, rOuter);
        context.DrawEllipse(InnerFaceFill, InnerFacePen, center, rInner, rInner);

        // 36 graduation ticks (10 / 30 / 90 deg) matching 3D-printed ring
        for (int deg = 0; deg < 360; deg += 10)
        {
            double rad = deg * (Math.PI / 180.0);
            double cos = Math.Cos(rad);
            double sin = Math.Sin(rad);
            bool isMajor = deg % 90 == 0;
            bool isMed = deg % 30 == 0;
            double len = isMajor ? rOuter * 0.105 : (isMed ? rOuter * 0.085 : rOuter * 0.055);
            IPen pen = isMajor ? MajorTickPen : (isMed ? MediumTickPen : MinorTickPen);

            var p1 = new Point(cx + (rTickOuter - len) * cos, cy - (rTickOuter - len) * sin);
            var p2 = new Point(cx + rTickOuter * cos, cy - rTickOuter * sin);
            context.DrawLine(pen, p1, p2);
        }

        // Cardinal labels 0, 90, 180, 270 matching physical dial (clear of tick tips)
        double rLabel = rOuter * 0.72;
        DrawCardinalLabel(context, cx + rLabel, cy, "0");
        DrawCardinalLabel(context, cx, cy - rLabel, "90");
        DrawCardinalLabel(context, cx - rLabel, cy, "180");
        DrawCardinalLabel(context, cx, cy + rLabel, "270");

        // Target ghost needle & outer diamond marker
        double tgtRad = Wrap360(TargetDeg) * (Math.PI / 180.0);
        double tc = Math.Cos(tgtRad);
        double ts = Math.Sin(tgtRad);
        var tgtTip = new Point(cx + (rOuter * 0.85) * tc, cy - (rOuter * 0.85) * ts);
        context.DrawLine(TargetDashPen, center, tgtTip);
        DrawTargetDiamond(context, new Point(cx + (rOuter * 0.96) * tc, cy - (rOuter * 0.96) * ts), 4.5);

        // Actual balanced pointer arrow (sharp tip + rounded counterweight tail)
        double actRad = Wrap360(ActualDeg) * (Math.PI / 180.0);
        DrawBalancedPointer(context, center, actRad, rOuter * 0.78, rOuter * 0.30);

        // Center hub
        double hubR = Math.Max(5.5, rOuter * 0.10);
        context.DrawEllipse(HubFill, null, center, hubR, hubR);
        context.DrawEllipse(HubCapFill, null, center, hubR * 0.42, hubR * 0.42);

        // Subtle CCW hint & multi-turn pill when |ActualDeg| >= 360
        var ccwFt = new FormattedText("CCW (+)", CultureInfo.InvariantCulture, FlowDirection.LeftToRight, SubTypeface, 9.5, LabelMutedBrush);
        context.DrawText(ccwFt, new Point(cx - ccwFt.Width * 0.5, cy + rInner * 0.36));

        int turns = (int)Math.Truncate(ActualDeg / 360.0);
        if (turns != 0)
        {
            string turnTxt = string.Create(CultureInfo.InvariantCulture, $"{turns:+#;-#;0} vòng");
            var turnFt = new FormattedText(turnTxt, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, MonoTypeface, 10.0, PointerFill);
            var pillRect = new Rect(cx - turnFt.Width * 0.5 - 6.0, cy - rInner * 0.56 - 2.0, turnFt.Width + 12.0, turnFt.Height + 4.0);
            context.DrawRectangle(AccentSoftFill, null, pillRect, 8.0, 8.0);
            context.DrawText(turnFt, new Point(cx - turnFt.Width * 0.5, cy - rInner * 0.56));
        }
    }

    private static void DrawCardinalLabel(DrawingContext context, double x, double y, string text)
    {
        var ft = new FormattedText(text, CultureInfo.InvariantCulture, FlowDirection.LeftToRight, LabelTypeface, 11.0, LabelPrimaryBrush);
        context.DrawText(ft, new Point(x - ft.Width * 0.5, y - ft.Height * 0.5));
    }

    private static void DrawTargetDiamond(DrawingContext context, Point pt, double r)
    {
        var geom = new StreamGeometry();
        using (StreamGeometryContext g = geom.Open())
        {
            g.BeginFigure(new Point(pt.X, pt.Y - r), isFilled: true);
            g.LineTo(new Point(pt.X + r, pt.Y));
            g.LineTo(new Point(pt.X, pt.Y + r));
            g.LineTo(new Point(pt.X - r, pt.Y));
            g.EndFigure(isClosed: true);
        }
        context.DrawGeometry(TargetBrush, null, geom);
    }

    private static void DrawBalancedPointer(DrawingContext context, Point center, double rad, double tipLen, double tailLen)
    {
        double cos = Math.Cos(rad);
        double sin = Math.Sin(rad);
        // Unit vector along arrow (CCW math) & perpendicular vector
        double ux = cos;
        double uy = -sin;
        double px = -uy;
        double py = ux;

        Point ToPt(double along, double perp)
            => new(center.X + along * ux + perp * px, center.Y + along * uy + perp * py);

        // Counterweight tail (back side)
        var tailGeom = new StreamGeometry();
        using (StreamGeometryContext g = tailGeom.Open())
        {
            g.BeginFigure(ToPt(0.0, -4.0), isFilled: true);
            g.LineTo(ToPt(-tailLen, -5.0));
            g.LineTo(ToPt(-tailLen - 4.0, 0.0));
            g.LineTo(ToPt(-tailLen, 5.0));
            g.LineTo(ToPt(0.0, 4.0));
            g.EndFigure(isClosed: true);
        }
        context.DrawGeometry(PointerTailFill, null, tailGeom);

        // Sharp pointer blade (front side)
        var arrowGeom = new StreamGeometry();
        using (StreamGeometryContext g = arrowGeom.Open())
        {
            g.BeginFigure(ToPt(0.0, -4.4), isFilled: true);
            g.LineTo(ToPt(tipLen - 11.0, -2.5));
            g.LineTo(ToPt(tipLen, 0.0));
            g.LineTo(ToPt(tipLen - 11.0, 2.5));
            g.LineTo(ToPt(0.0, 4.4));
            g.EndFigure(isClosed: true);
        }
        context.DrawGeometry(PointerFill, PointerBorderPen, arrowGeom);
    }
}

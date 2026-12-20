using Avalonia;
using Avalonia.Controls;

namespace EscDemoStudio.Controls;

public enum StatusTone
{
    Neutral,
    Info,
    Success,
    Warning,
    Danger,
}

public static class StatusHelper
{
    public static readonly AttachedProperty<StatusTone> ToneProperty =
        AvaloniaProperty.RegisterAttached<Control, StatusTone>("Tone", typeof(StatusHelper), StatusTone.Neutral);

    static StatusHelper()
    {
        ToneProperty.Changed.AddClassHandler<Control>((ctrl, args) =>
        {
            if (args.NewValue is StatusTone tone)
            {
                ApplyTone(ctrl, tone);
            }
        });
    }

    public static StatusTone GetTone(Control control) => control.GetValue(ToneProperty);
    public static void SetTone(Control control, StatusTone value) => control.SetValue(ToneProperty, value);

    private static void ApplyTone(Control ctrl, StatusTone tone)
    {
        ctrl.Classes.Set("neutral", tone == StatusTone.Neutral);
        ctrl.Classes.Set("info", tone == StatusTone.Info);
        ctrl.Classes.Set("success", tone == StatusTone.Success);
        ctrl.Classes.Set("warning", tone == StatusTone.Warning);
        ctrl.Classes.Set("danger", tone == StatusTone.Danger);
    }
}

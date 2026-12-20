using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using EscDemoStudio.Core;

namespace EscDemoStudio.ViewModels;

public sealed partial class PresetChipItem : ObservableObject
{
    private readonly Action<int> _apply;

    public PresetChipItem(string label, int value, Action<int> apply)
    {
        _label = label;
        Value = value;
        _apply = apply;
        SelectCommand = new RelayCommand(() => _apply(Value));
    }

    [ObservableProperty]
    private string _label;

    public int Value { get; set; }
    public IRelayCommand SelectCommand { get; }
}

public sealed partial class TelemetryRowItem : ObservableObject
{
    public TelemetryRowItem(
        string metricName,
        string measuredValue,
        string calibParamName,
        string calibValue)
    {
        _metricName = metricName;
        _measuredValue = measuredValue;
        _calibParamName = calibParamName;
        _calibValue = calibValue;
    }

    [ObservableProperty] private string _metricName;
    [ObservableProperty] private string _measuredValue;
    [ObservableProperty] private string _calibParamName;
    [ObservableProperty] private string _calibValue;
}

public sealed record BenchmarkComparisonRow(
    string Scenario,
    string RmsPos,
    string MaxPos,
    string RmsVel,
    string Note);

public sealed record ScopeDecimChoice(string Label, int Decim);
public sealed record ScopeTrigChoice(string Label, ScopeTrigger Trig);
public sealed record ScopeAvgChoice(string Label, int Avg);

public enum DriveControlMode : byte
{
    Speed = 0,
    Position = 1,
    Torque = 2,
    OpenLoop = 3,
}

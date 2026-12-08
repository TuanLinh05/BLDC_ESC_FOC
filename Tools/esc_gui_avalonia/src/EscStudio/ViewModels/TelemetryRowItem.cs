using CommunityToolkit.Mvvm.ComponentModel;

namespace EscStudio.ViewModels;

public sealed partial class TelemetryRowItem : ObservableObject
{
    public TelemetryRowItem(string metricName, string measuredValue, string calibParamName, string calibValue)
    {
        MetricName = metricName;
        _measuredValue = measuredValue;
        CalibParamName = calibParamName;
        _calibValue = calibValue;
    }

    public string MetricName { get; }

    [ObservableProperty]
    private string _measuredValue;

    public string CalibParamName { get; }

    [ObservableProperty]
    private string _calibValue;
}

using EscStudio.Core;
using Microsoft.Extensions.Time.Testing;
using R3;
using Xunit;

namespace EscStudio.Tests;

public sealed class AutoCalibTests
{
    [Fact]
    public void AutoCalib_Completes_4Stages_On_Mock_A2212()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime, TimeSpan.FromSeconds(5));

        CalibResult? result = null;
        string? failed = null;
        int stageCount = 0;
        using var d1 = calib.StageChanged.Subscribe(_ => stageCount++);
        using var d2 = calib.Completed.Subscribe(r => result = r);
        using var d3 = calib.Failed.Subscribe(err => failed = err);

        Assert.False(calib.Start());
        Assert.NotNull(failed);

        failed = null;
        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        transport.SendCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600));

        Assert.True(calib.Start());
        for (int i = 0; i < 28 && calib.IsRunning; i++)
        {
            transport.StepMock(50);
        }

        Assert.Null(failed);
        Assert.False(calib.IsRunning);
        Assert.NotNull(result);
        Assert.True(result!.Calibrated);
        Assert.True(result.FocIdentSupported);
        Assert.Equal(105, result.RsMohm);
        Assert.Equal(25, result.LsUh);
        Assert.Equal(895, result.FluxUwb);
        Assert.Equal(4, stageCount);
    }

    [Fact]
    public void AutoCalib_Aborts_Deterministically_On_FakeTimeProvider_Timeout()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime, TimeSpan.FromMilliseconds(300));

        string? failure = null;
        using var d = calib.Failed.Subscribe(msg => failure = msg);

        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        transport.SendCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600));
        Assert.True(calib.Start());

        // Step past CAL_ZERO so it enters IDENT_RS_LS, then stall without stepping mock clock -> timer fires
        transport.StepMock(20);
        Assert.True(calib.IsRunning);

        fakeTime.Advance(TimeSpan.FromMilliseconds(350));
        Assert.False(calib.IsRunning);
        Assert.NotNull(failure);
        Assert.Contains("Quá thời gian chờ", failure, StringComparison.Ordinal);
    }

    [Fact]
    public void AutoCalib_Aborts_When_Hardware_Fault_Occurs()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        using var calib = new AutoCalibCoordinator(transport);

        string? failure = null;
        using var d = calib.Failed.Subscribe(msg => failure = msg);

        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        Assert.True(calib.Start());
        transport.SetMockVbus(16.8);
        transport.StepMock(25);

        Assert.False(calib.IsRunning);
        Assert.NotNull(failure);
        Assert.Contains("FAULT", failure, StringComparison.OrdinalIgnoreCase);
    }
}

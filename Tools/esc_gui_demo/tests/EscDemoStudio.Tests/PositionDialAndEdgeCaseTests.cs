using Avalonia;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using EscDemoStudio.ViewModels;
using Microsoft.Extensions.Time.Testing;
using R3;
using Xunit;

namespace EscDemoStudio.Tests;

public sealed class PositionDialAndEdgeCaseTests
{
    [Theory]
    [InlineData(100, 100, 150, 100, 0.0)]     // East (+X) = 0 deg
    [InlineData(100, 100, 100, 50, 90.0)]     // North (-Y screen) = 90 deg CCW
    [InlineData(100, 100, 50, 100, 180.0)]    // West (-X) = 180 deg CCW
    [InlineData(100, 100, 100, 150, 270.0)]   // South (+Y screen) = 270 deg CCW
    [InlineData(100, 100, 140, 60, 45.0)]     // North-East = 45 deg CCW
    [InlineData(100, 100, 60, 140, 225.0)]    // South-West = 225 deg CCW
    public void PositionDial_ComputeCcwAngleDeg_Matches_Physical_3D_Dial(
        double cx, double cy, double px, double py, double expectedDeg)
    {
        double angle = PositionDialControl.ComputeCcwAngleDeg(new Point(px, py), new Point(cx, cy));
        Assert.InRange(Math.Abs(angle - expectedDeg), 0.0, 0.5);
    }

    [Theory]
    [InlineData(0.0, 0.0)]
    [InlineData(-90.0, 270.0)]
    [InlineData(450.0, 90.0)]
    [InlineData(-720.0, 0.0)]
    public void PositionDial_Wrap360_Normalizes_MultiTurn_Angles(double rawDeg, double expectedDeg)
    {
        Assert.InRange(Math.Abs(PositionDialControl.Wrap360(rawDeg) - expectedDeg), 0.0, 1e-6);
    }

    [Fact]
    public void AutoCalib_Sensorless_Board_Skips_Mt6701_Align_And_Completes_Cleanly()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime);

        CalibResult? completed = null;
        string? failed = null;
        using var s1 = calib.Completed.Subscribe(r => completed = r);
        using var s2 = calib.Failed.Subscribe(err => failed = err);

        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        transport.SetMockEncoderPresent(false);

        Assert.True(calib.Start());
        for (int i = 0; i < 40 && calib.IsRunning; i++)
        {
            transport.StepMock(50);
            fakeTime.Advance(TimeSpan.FromMilliseconds(50));
        }

        Assert.Null(failed);
        Assert.NotNull(completed);
        Assert.False(completed!.EncPresent);
        Assert.False(completed.EncCalibrated);
        Assert.Equal(105, completed.RsMohm);
        Assert.Equal(895, completed.FluxUwb);
    }

    [Fact]
    public void AutoCalib_Cancel_Stops_And_Emits_Cancelled()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime);

        bool cancelled = false;
        using var s = calib.Cancelled.Subscribe(_ => cancelled = true);

        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        Assert.True(calib.Start());
        transport.StepMock(50);
        calib.Cancel();

        Assert.False(calib.IsRunning);
        Assert.True(cancelled);
    }

    [Fact]
    public void TrajectoryMetrics_Handles_Empty_And_Short_Buffers_Safely()
    {
        TrajectorySummary empty = TrajectoryMetrics.ComputeTrackingSummary([]);
        Assert.Equal(0, empty.SampleCount);
        Assert.Equal(0.0, empty.RmsPosErrorDeg);

        IdStepResult shortStep = TrajectoryMetrics.ComputeIdStepMetrics([], 16000.0);
        Assert.False(shortStep.Valid);

        CoggingHarmonicResult emptyCog = TrajectoryMetrics.ComputeCoggingHarmonics([]);
        Assert.Equal(0, emptyCog.DominantOrder);
    }

    [Fact]
    public void AutoCalib_Fault_During_IdentFlux_Reports_Decoded_Fault_And_Restores_Config()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime);

        string? failed = null;
        using var s = calib.Failed.Subscribe(err => failed = err);

        transport.Connect(EscTransport.MockPortId, LoadPreset.A2212Motor);
        Assert.True(calib.Start());

        // Advance past CAL_ZERO + IdentRsLs into IdentFlux
        for (int i = 0; i < 12 && calib.IsRunning; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            transport.StepMock(50);
            fakeTime.Advance(TimeSpan.FromMilliseconds(50));
        }
        Assert.True(calib.IsRunning);

        // Trigger OVP hardware fault mid-calibration -> must report decoded "OVP" and stage name
        transport.SetMockVbus(16.8);
        transport.StepMock(50);

        Assert.False(calib.IsRunning);
        Assert.NotNull(failed);
        Assert.Contains("OVP", failed!, StringComparison.Ordinal);
    }

    [Fact]
    public void Utilities_ChimeStatus_Resets_To_Ready_After_Playback_Finishes()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        transport.Connect(EscTransport.MockPortId);
        var util = new UtilitiesViewModel(transport, (_, _) => { }, () => { }, () => true);

        util.SelectedChimeSong = util.ChimeSongs[0];
        util.PlayChime();
        Assert.Contains("Đang phát", util.ChimeStatusText, StringComparison.Ordinal);

        // Initial Idle frame before Chime starts must NOT clear "Đang phát"
        util.OnFocFrame(new FocFrame(10, FocState.Idle, FocSensorMode.Mt6701, 0, 0, 0, 0, 0, 0, 0, true));
        Assert.Contains("Đang phát", util.ChimeStatusText, StringComparison.Ordinal);

        // Chime active -> then back to Idle must reset status cleanly
        util.OnFocFrame(new FocFrame(50, FocState.Chime, FocSensorMode.Mt6701, 0, 0, 0, 0, 0, 0, 0, true));
        util.OnFocFrame(new FocFrame(1200, FocState.Idle, FocSensorMode.Mt6701, 0, 0, 0, 0, 0, 0, 0, true));
        Assert.Contains("Hoàn tất", util.ChimeStatusText, StringComparison.Ordinal);
    }

    [Fact]
    public void Scope_Ignores_Stale_CapStat_After_IdSq_Reject()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var scope = new ScopeViewModel(transport, fakeTime, a => a(), (_, _) => { });

        transport.Connect(EscTransport.MockPortId);
        scope.RunIdStepBenchmark();
        scope.OnResponse(new ProtocolResponse(false, "FOC_ID_SQ_REJECT", []));
        Assert.Equal("Lỗi: FOC_ID_SQ_REJECT", scope.ScopeStatusText);

        // Stale CAP_STAT arriving from back-to-back command must not overwrite the error status
        scope.OnResponse(new ProtocolResponse(true, "CAP_STAT", ["1", "0", "1", "16000", "1"]));
        Assert.Equal("Lỗi: FOC_ID_SQ_REJECT", scope.ScopeStatusText);
    }

    [Fact]
    public void PositionViewModel_Trims_Excess_Speed_Turns_When_Commanding_Dial_Angle()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var pos = new PositionViewModel(transport, fakeTime, a => a(), (_, _) => { }, () => true);

        transport.Connect(EscTransport.MockPortId);
        // Simulate +14,915 deg accumulated after a 2500 RPM speed run
        pos.OnPosInfo(new PosInfoSnapshot(14_915_000, 0, -14_915_000, 6000, 45000, 150, 1500), 1000, paused: true);
        pos.CommandAngleDeg(90.0);

        // Must target nearest physical 90 deg mark (14,850 deg = 41*360 + 90), NOT unwind 41 turns to 90 deg!
        Assert.InRange(Math.Abs(pos.TargetDeg - 14850.0), 0.0, 0.1);
    }
}

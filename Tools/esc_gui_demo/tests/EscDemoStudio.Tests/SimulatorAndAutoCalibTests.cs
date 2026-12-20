using EscDemoStudio.Core;
using Microsoft.Extensions.Time.Testing;
using R3;
using Xunit;

namespace EscDemoStudio.Tests;

public sealed class SimulatorAndAutoCalibTests
{
    [Fact]
    public void Simulator_Supports_V39_Position_Home_Trajectory_Cogging_IdSq_Chime_And_Nvm()
    {
        var sim = new EscBoardSimulator(vBusV: 12.1, noiseLsb: 0.0);

        // INFO reports v3.9.1
        var infoResp = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildInfo()).AsSpan());
        Assert.True(infoResp.Ok);
        Assert.Contains("3.9.1-foc-f401", infoResp.Extra[0], StringComparison.Ordinal);

        // Position requires MT6701 calibrated -> rejected before FOC_ALIGN
        var rejPos = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocPos(90000)).AsSpan());
        Assert.False(rejPos.Ok);

        // Run FOC_ALIGN
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocAlign()).AsSpan()).Ok);
        for (int i = 0; i < 20; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
        }
        var encInfo = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildEncInfo()).AsSpan());
        Assert.True(EscProtocol.TryParseEncInfo(encInfo, out EncInfoSnapshot enc));
        Assert.True(enc.Present);
        Assert.True(enc.Calibrated);

        // Command FOC_POS to +90 deg and verify convergence
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocPos(90000)).AsSpan()).Ok);
        for (int i = 0; i < 25; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
        }
        var posResp = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocPosInfo()).AsSpan());
        Assert.True(EscProtocol.TryParsePosInfo(posResp, out PosInfoSnapshot pos));
        Assert.InRange(pos.PosDeg, 89.5, 90.5);
        Assert.InRange(Math.Abs(pos.ErrorDeg), 0.0, 0.5);

        // Set permanent Home 0 deg -> current angle becomes 0 deg!
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocHomeSet()).AsSpan()).Ok);
        var posAfterHome = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocPosInfo()).AsSpan());
        Assert.True(EscProtocol.TryParsePosInfo(posAfterHome, out PosInfoSnapshot pos0));
        Assert.InRange(Math.Abs(pos0.PosDeg), 0.0, 0.2);

        // Stop -> Save NVM -> Reset -> Load
        sim.HandleCommand(EscProtocol.BuildStop());
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocBootSong(2)).AsSpan()).Ok);
        var saveResp = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocSave()).AsSpan());
        Assert.True(saveResp.Ok);
        Assert.Equal("FOC_SAVE", saveResp.Tag);

        // Chime playback -> plays and self-terminates to IDLE
        var chimeResp = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocChime(0)).AsSpan());
        Assert.True(chimeResp.Ok);
        Assert.Equal(EscMode.Foc, sim.Mode);
        for (int i = 0; i < 30; i++)
        {
            sim.Step(50);
        }
        Assert.Equal(EscMode.Idle, sim.Mode);

        // Anti-Cogging 2-pass calibration + 256-bin readout
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocCalCogging()).AsSpan()).Ok);
        for (int i = 0; i < 190; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
        }
        Assert.Equal(EscMode.Idle, sim.Mode);
        var cogInfo = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocCogInfo()).AsSpan());
        Assert.True(EscProtocol.TryParseCogInfo(cogInfo, out CogInfoSnapshot cog));
        Assert.True(cog.Valid);
        Assert.True(cog.Enabled);
        Assert.True(cog.PeakMa >= 150);

        var binResp = EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocCogGet(0)).AsSpan());
        Assert.True(EscProtocol.TryParseCogBin(binResp, out int st, out short[] vals));
        Assert.Equal(0, st);
        Assert.Equal(8, vals.Length);

        // Trajectory FOC FF=100% vs STEP6_TRAJ emits TRJ frames
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocTraj(TrajectoryType.Trapezoid, 360000, 180, 100)).AsSpan()).Ok);
        int trjCount = 0;
        for (int i = 0; i < 12; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
            foreach (string line in sim.DrainPendingLines())
            {
                if (EscProtocol.TryParseTrajectory(line.AsSpan(), out _))
                {
                    trjCount++;
                }
            }
        }
        Assert.True(trjCount >= 80);
        sim.HandleCommand(EscProtocol.BuildStop());

        // v3.9.1 Classic Voltage-Mode Six-Step: pure Pos P -> Speed PI -> Duty (no inner current loop, ff ignored)
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildStep6Traj(TrajectoryType.Trapezoid, 360000, 180, 100)).AsSpan()).Ok);
        int s6Count = 0;
        int s6MaxDutyPm = 0;
        for (int i = 0; i < 16; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
            foreach (string line in sim.DrainPendingLines())
            {
                if (EscProtocol.TryParseTrajectory(line.AsSpan(), out TrajectoryFrame trj))
                {
                    s6Count++;
                    if (trj.DutyPm > s6MaxDutyPm)
                    {
                        s6MaxDutyPm = trj.DutyPm;
                    }
                }
            }
        }
        Assert.True(s6Count >= 100);
        Assert.InRange(s6MaxDutyPm, 10, 145);
        Assert.True(EscProtocol.TryParseFoc(sim.FormatFoc().AsSpan(), out FocFrame s6Foc));
        Assert.Equal(FocState.Step6Pos, s6Foc.State);
        Assert.Equal(0, s6Foc.IqRefMa);
        sim.HandleCommand(EscProtocol.BuildStop());

        // Id Square Wave + 16 kHz Scope Capture
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocIdSq(1500, 100)).AsSpan()).Ok);
        Assert.True(EscProtocol.ParseResponse(sim.HandleCommand(EscProtocol.BuildFocCap(1, ScopeTrigger.Step, 1)).AsSpan()).Ok);
        sim.HandleCommand(EscProtocol.BuildFocCapDump());
        var capSamples = new List<ScopeSample>();
        foreach (string line in sim.DrainPendingLines())
        {
            if (EscProtocol.TryParseScopeSample(line.AsSpan(), out ScopeSample s))
            {
                capSamples.Add(s);
            }
        }
        Assert.Equal(EscProtocol.ScopeLen, capSamples.Count);
        IdStepResult stepMetrics = TrajectoryMetrics.ComputeIdStepMetrics(capSamples, 16000.0);
        Assert.True(stepMetrics.Valid);
        Assert.InRange(stepMetrics.RiseTimeMs, 0.7, 2.5);
    }

    [Fact]
    public void AutoCalibCoordinator_Runs_Full_5Stage_Flow_With_MT6701_Align_And_Handles_Timeout()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var calib = new AutoCalibCoordinator(transport, fakeTime, TimeSpan.FromSeconds(6));

        var stages = new List<CalibStageEvent>();
        CalibResult? completed = null;
        string? failed = null;

        using var d1 = calib.StageChanged.Subscribe(e => stages.Add(e));
        using var d2 = calib.Completed.Subscribe(r => completed = r);
        using var d3 = calib.Failed.Subscribe(msg => failed = msg);

        // Guard: fails when disconnected
        Assert.False(calib.Start());
        Assert.NotNull(failed);

        // Connect mock and run full 5-stage Auto Calib (0A -> Rs/Ls -> Flux -> MT6701 Align -> Summary)
        failed = null;
        transport.Connect(EscTransport.MockPortId);
        Assert.True(calib.Start());
        for (int i = 0; i < 45 && calib.IsRunning; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            transport.StepMock(50);
            fakeTime.Advance(TimeSpan.FromMilliseconds(50));
        }

        Assert.Null(failed);
        Assert.NotNull(completed);
        Assert.True(completed!.Calibrated);
        Assert.True(completed.EncPresent);
        Assert.True(completed.EncCalibrated);
        Assert.Equal(105, completed.RsMohm);
        Assert.Equal(25, completed.LsUh);
        Assert.Equal(895, completed.FluxUwb);
        Assert.True(stages.Count >= 5);

        // Timeout test via FakeTimeProvider when mock is not stepped
        Assert.True(calib.Start());
        fakeTime.Advance(TimeSpan.FromSeconds(7));
        Assert.False(calib.IsRunning);
        Assert.NotNull(failed);
    }
}

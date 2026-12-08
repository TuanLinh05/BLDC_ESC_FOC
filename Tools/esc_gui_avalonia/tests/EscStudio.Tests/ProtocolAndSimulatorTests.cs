using EscStudio.Core;
using Xunit;

namespace EscStudio.Tests;

public sealed class ProtocolAndSimulatorTests
{
    [Fact]
    public void Crc8_And_Frame_Verify_Work_Accurately()
    {
        Assert.Equal(0x00, EscProtocol.Crc8(""u8));
        Assert.Equal(0xF4, EscProtocol.Crc8("123456789"u8));

        string ping = EscProtocol.BuildPing();
        Assert.True(EscProtocol.TryVerifyFrame(ping, out string payload));
        Assert.Equal("PING", payload);

        string corrupted = ping.Replace("PING", "PONG", StringComparison.Ordinal);
        Assert.False(EscProtocol.TryVerifyFrame(corrupted, out _));
    }

    [Fact]
    public void Parsers_Decode_Telemetry_Sensorless_Foc_And_Scope()
    {
        var sim = new EscBoardSimulator(load: LoadPreset.A2212Motor, noiseLsb: 0.0);
        string telLine = sim.FormatTelemetry();
        Assert.True(EscProtocol.TryParseTelemetry(telLine, out TelemetryFrame tel));
        Assert.Equal(EscMode.Idle, tel.Mode);
        Assert.InRange(tel.VBusMv, 11800, 12200);

        Assert.Contains("OK,FOC_CAP", sim.HandleCommand(EscProtocol.BuildFocCap(1, ScopeTrigger.Theta0, 4)));
        Assert.Contains("OK,CAP_DUMP", sim.HandleCommand(EscProtocol.BuildFocCapDump()));
        IReadOnlyList<string> dumped = sim.DrainPendingLines();
        Assert.Equal(EscProtocol.ScopeLen + 1, dumped.Count);
        Assert.True(EscProtocol.TryParseScopeSample(dumped[0], out ScopeSample first));
        Assert.Equal(0, first.Idx);
    }

    [Fact]
    public void Simulator_6Step_And_Foc_ClosedLoop_And_FaultRecovery()
    {
        var sim = new EscBoardSimulator(load: LoadPreset.A2212Motor, noiseLsb: 0.0);
        Assert.Contains("OK,LIMIT", sim.HandleCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600)));
        Assert.Contains("OK,CAL_DONE", sim.HandleCommand(EscProtocol.BuildCalZero()));

        // Run 6-Step Sensorless RPM
        Assert.Contains("OK,SL_RPM", sim.HandleCommand(EscProtocol.BuildSlRpm(3000, 0)));
        for (int i = 0; i < 30; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
        }
        Assert.True(EscProtocol.TryParseSensorless(sim.FormatSensorless(), out SensorlessFrame sl));
        Assert.Equal(SlState.Closed, sl.State);
        Assert.True(sl.Rpm >= 1500);

        // Stop -> FOC Closed RPM
        Assert.Contains("OK,STOP", sim.HandleCommand(EscProtocol.BuildStop()));
        Assert.Contains("OK,FOC_RPM", sim.HandleCommand(EscProtocol.BuildFocRpm(2800, 0, FocSensorMode.Hybrid)));
        for (int i = 0; i < 36; i++)
        {
            sim.HandleCommand(EscProtocol.BuildPing());
            sim.Step(50);
        }
        Assert.True(EscProtocol.TryParseFoc(sim.FormatFoc(), out FocFrame foc));
        Assert.Equal(FocState.ClosedRpm, foc.State);
        Assert.True(foc.ObsLocked);
        Assert.InRange(foc.Rpm, 2200, 3200);

        // OVP Fault Latch & Clear
        sim.VBusV = 16.5;
        sim.Step(20);
        Assert.Equal(EscMode.Fault, sim.Mode);
        Assert.True((sim.FaultMask & (uint)EscFault.Ovp) != 0);

        sim.VBusV = 12.0;
        Assert.Contains("OK,CLEAR", sim.HandleCommand(EscProtocol.BuildClear()));
        Assert.Equal(EscMode.Idle, sim.Mode);
    }
}

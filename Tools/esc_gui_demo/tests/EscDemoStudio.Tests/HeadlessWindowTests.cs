using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Threading;
using Avalonia.VisualTree;
using EscDemoStudio.Controls;
using EscDemoStudio.Core;
using EscDemoStudio.ViewModels;
using EscDemoStudio.Views;
using Microsoft.Extensions.Time.Testing;
using Xunit;

namespace EscDemoStudio.Tests;

public sealed class HeadlessWindowTests
{
    private const string PreviewDir = @"D:\Antigravity\2026-12-08\esc_gui_demo_preview";

    [Fact]
    public void No_Ai_Em_Or_En_Dashes_In_EscDemoStudio_Sources()
    {
        string srcRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "EscDemoStudio"));
        var offenders = new List<string>();
        foreach (string file in Directory.EnumerateFiles(srcRoot, "*.*", SearchOption.AllDirectories))
        {
            if (!file.EndsWith(".cs", StringComparison.Ordinal) && !file.EndsWith(".axaml", StringComparison.Ordinal))
            {
                continue;
            }
            if (file.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}", StringComparison.Ordinal) ||
                file.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}", StringComparison.Ordinal))
            {
                continue;
            }
            string text = File.ReadAllText(file);
            if (text.Contains('\u2014') || text.Contains('\u2013'))
            {
                offenders.Add(Path.GetRelativePath(srcRoot, file));
            }
        }
        Assert.Empty(offenders);
    }

    [Fact]
    public void No_Malformed_Custom_Numeric_Format_Specifiers_In_Sources()
    {
        string srcRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "EscDemoStudio"));
        var regex = new System.Text.RegularExpressions.Regex(@":[-+]?0\.[1-9]");
        var offenders = new List<string>();
        foreach (string file in Directory.EnumerateFiles(srcRoot, "*.cs", SearchOption.AllDirectories))
        {
            if (file.Contains($"{Path.DirectorySeparatorChar}obj{Path.DirectorySeparatorChar}", StringComparison.Ordinal) ||
                file.Contains($"{Path.DirectorySeparatorChar}bin{Path.DirectorySeparatorChar}", StringComparison.Ordinal))
            {
                continue;
            }
            string text = File.ReadAllText(file);
            if (regex.IsMatch(text))
            {
                offenders.Add(Path.GetRelativePath(srcRoot, file));
            }
        }
        Assert.Empty(offenders);
    }

    [AvaloniaFact]
    public void Window_Fits_720p_With_5_Tabs_And_Zero_Root_ScrollOverflow()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var vm = new MainViewModel(transport, timeProvider: fakeTime);
        var window = new MainWindow { DataContext = vm };

        window.Show();
        window.Width = 1280;
        window.Height = 720;
        Dispatcher.UIThread.RunJobs();

        var tabs = window.FindControl<TabControl>("ViewTabs")!;
        Assert.Equal(5, tabs.ItemCount);

        bool anyShellScroll = window.GetVisualDescendants()
            .OfType<ScrollViewer>()
            .Any(sv => sv.FindAncestorOfType<ComboBox>() is null
                    && sv.FindAncestorOfType<TextBox>() is null);
        Assert.False(anyShellScroll);

        // Collapsible calibration card toggle works smoothly
        Assert.True(vm.IsCalibExpanded);
        vm.ToggleCalibExpanded();
        Dispatcher.UIThread.RunJobs();
        Assert.False(vm.IsCalibExpanded);
        vm.ToggleCalibExpanded();
        Dispatcher.UIThread.RunJobs();
        Assert.True(vm.IsCalibExpanded);

        window.Close();
    }

    [AvaloniaFact]
    public void Full_V39_Demo_EndToEnd_And_Capture_All_Tabs_Previews()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        var fakeTime = new FakeTimeProvider();
        using var vm = new MainViewModel(transport, timeProvider: fakeTime);
        var window = new MainWindow { DataContext = vm };

        window.Show();
        window.Width = 1280;
        window.Height = 720;
        Dispatcher.UIThread.RunJobs();

        Directory.CreateDirectory(PreviewDir);

        // 0) Connect Mock v3.9 & Run 5-stage AutoCalib (incl. MT6701 Align)
        vm.SelectedPort = vm.Ports.First(p => p.PortId == EscTransport.MockPortId);
        vm.ConnectSelected();
        transport.SendCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600));
        Dispatcher.UIThread.RunJobs();
        Assert.True(vm.IsConnected);

        vm.StartAutoCalib();
        for (int i = 0; i < 45 && vm.AutoCalib.IsRunning; i++)
        {
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.False(vm.AutoCalib.IsRunning);
        Assert.NotNull(vm.AutoCalib.LastResult);
        Assert.True(vm.IsEncoderCalibrated);
        Assert.Contains("105 mOhm", vm.RsText, StringComparison.Ordinal);
        Assert.Contains("MT6701: OK", vm.EncoderText, StringComparison.Ordinal);

        // 1) Tab 1: FOC Speed @ 2800 RPM (MT6701) -> verify live plots & capture screenshot
        vm.SelectedTabIndex = 0;
        vm.SelectDriveMode("speed");
        vm.SetSetpoint(2800);
        vm.StartMotor();
        for (int i = 0; i < 36; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.NotNull(vm.LastFoc);
        Assert.Equal(FocState.ClosedRpm, vm.LastFoc!.Value.State);
        Assert.True(vm.LastFoc!.Value.Rpm > 2000);
        SaveFrame(window, Path.Combine(PreviewDir, "tab1_live_1280x720.png"));

        // 2) Tab 2: Position 360 deg CCW Dial + Multi-Turn + Home 0 deg + Auto Demo Sequence
        vm.TriggerEstop();
        StepSimAndTime(transport, fakeTime, 50);
        vm.Position.ZeroPosition();
        StepSimAndTime(transport, fakeTime, 50);

        vm.SelectedTabIndex = 1;
        vm.SelectDriveMode("position");
        Dispatcher.UIThread.RunJobs();

        var dial = window.GetVisualDescendants().OfType<PositionDialControl>().FirstOrDefault();
        Assert.NotNull(dial);

        vm.Position.CommandAngleDeg(90);
        for (int i = 0; i < 25; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.InRange(vm.Position.ActualDeg, 85.0, 95.0);
        Assert.Equal("VỊ TRÍ (FOC)", vm.KpiPrimaryLabel);

        // Multi-turn move to +270 deg so dial needle & plots show crisp step response
        vm.Position.CommandAngleDeg(270);
        for (int i = 0; i < 20; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.InRange(vm.Position.ActualDeg, 260.0, 280.0);
        SaveFrame(window, Path.Combine(PreviewDir, "tab2_position_1280x720.png"));

        // Verify Home 0 deg set & Dial Demo sequence toggle
        vm.Position.SetHomeZero();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Contains("Đã đặt", vm.Position.HomeStatusText, StringComparison.Ordinal);

        vm.Position.ToggleDialDemo();
        Assert.True(vm.Position.IsDialDemoRunning);
        fakeTime.Advance(TimeSpan.FromMilliseconds(1250));
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(90.0, vm.Position.TargetDeg, precision: 1);
        vm.Position.StopDialDemo();
        Assert.False(vm.Position.IsDialDemoRunning);

        // 3) Tab 3: FOC FF=0% vs FF=100% vs Sensored 6-Step Trajectory + Anti-Cogging 256-bin
        vm.SelectedTabIndex = 2;
        Dispatcher.UIThread.RunJobs();

        // Run A: FOC Trapezoid FF=0%
        vm.Trajectory.SelectTrajAlgo("foc");
        vm.Trajectory.SelectFf("0");
        vm.Trajectory.AmplitudeDeg = 360m;
        vm.Trajectory.CruiseRpm = 180m;
        vm.Trajectory.RunTrajectory();
        for (int i = 0; i < 45; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.True(vm.Trajectory.SampleCount >= 80);

        // Run B: FOC Trapezoid FF=100%
        vm.Trajectory.SelectFf("100");
        vm.Trajectory.RunTrajectory();
        for (int i = 0; i < 45; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.Single(vm.Trajectory.ComparisonRows);

        // Run C: Classic Voltage-Mode 6-Step (Pos P -> Speed PI -> Duty)
        vm.Trajectory.SelectTrajAlgo("step6");
        Dispatcher.UIThread.RunJobs();
        var ff0Btn = window.GetVisualDescendants().OfType<Button>().First(x => x.Name == "TrajFf0Button");
        var ff100Btn = window.GetVisualDescendants().OfType<Button>().First(x => x.Name == "TrajFf100Button");
        Assert.False(ff0Btn.IsEnabled);
        Assert.False(ff100Btn.IsEnabled);
        vm.Trajectory.RunTrajectory();
        for (int i = 0; i < 45; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.Equal(FocState.Step6Pos, vm.LastFoc!.Value.State);
        Assert.Equal(0, vm.LastFoc!.Value.IqRefMa);
        Assert.Equal(2, vm.Trajectory.ComparisonRows.Count);
        SaveFrame(window, Path.Combine(PreviewDir, "tab3_traj_step6_1280x720.png"));

        // Commit Run C and inspect A/B comparison table
        vm.Trajectory.CommitCurrentRunToComparison();
        vm.Trajectory.SelectBottomRightMode("2");
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(3, vm.Trajectory.ComparisonRows.Count);
        Assert.Contains("(PI->Duty)", vm.Trajectory.ComparisonRows[0].Scenario, StringComparison.Ordinal);
        Assert.DoesNotContain("+LUT", vm.Trajectory.ComparisonRows[0].Scenario, StringComparison.Ordinal);
        var compareList = window.GetVisualDescendants().OfType<ItemsControl>().First(x => x.Name == "CompareSpecList");
        Assert.False(compareList.IsHitTestVisible);
        SaveFrame(window, Path.Combine(PreviewDir, "tab3_compare_ab_1280x720.png"));

        // Anti-Cogging 256-bin calibration (8.75 s CW+CCW) + LUT download + Harmonic decomposition
        vm.Trajectory.StartCoggingCalib();
        for (int i = 0; i < 230 && (vm.Trajectory.IsCoggingCalibrating || vm.Trajectory.IsReadingCoggingLut || !vm.Trajectory.HasCoggingMapData); i++)
        {
            if (i % 4 == 0)
            {
                transport.SendCommand(EscProtocol.BuildPing());
            }
            StepSimAndTime(transport, fakeTime, 50);
        }
        Assert.True(vm.Trajectory.IsCoggingValid);
        Assert.True(vm.Trajectory.HasCoggingMapData);
        Assert.True(vm.Trajectory.IsCoggingEnabled);
        Assert.Contains("Hài trội", vm.Trajectory.CoggingHarmonicsText, StringComparison.Ordinal);
        vm.Trajectory.ToggleCoggingComp();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.False(vm.Trajectory.IsCoggingEnabled);
        vm.Trajectory.ToggleCoggingComp();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.True(vm.Trajectory.IsCoggingEnabled);
        SaveFrame(window, Path.Combine(PreviewDir, "tab3_cogging_map_1280x720.png"));

        // 4) Tab 4: 16 kHz Scope 3-Phase FFT + Auto-Repair + Id Square-Wave Step Response
        vm.SelectedTabIndex = 3;
        vm.SelectDriveMode("speed");
        vm.SetSetpoint(2400);
        vm.StartMotor();
        for (int i = 0; i < 20; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            StepSimAndTime(transport, fakeTime, 50);
        }

        vm.Scope.SelectedAvg = vm.Scope.AvgChoices.First(c => c.Avg == 4);
        Assert.Equal(ScopeTrigger.Theta0, vm.Scope.SelectedTrig.Trig);
        vm.Scope.CaptureScope();
        for (int i = 0; i < 10 && vm.Scope.SampleCount < EscProtocol.ScopeLen; i++)
        {
            StepSimAndTime(transport, fakeTime, 80);
        }
        Assert.Equal(EscProtocol.ScopeLen, vm.Scope.SampleCount);
        Assert.DoesNotContain("--", vm.Scope.Plot4Badge, StringComparison.Ordinal);

        // Auto-repair dropped scope indices
        vm.Scope.InjectDroppedIndicesForTest(17, 128, 511);
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(EscProtocol.ScopeLen, vm.Scope.SampleCount);
        Assert.Contains("512/512", vm.Scope.ScopeStatusText, StringComparison.Ordinal);
        SaveFrame(window, Path.Combine(PreviewDir, "tab4_scope_3ph_1280x720.png"));

        // Id Square-Wave Step Response Benchmark
        vm.Scope.SelectScopeMode("idstep");
        vm.Scope.IdStepAmpMa = 1500m;
        vm.Scope.IdStepFreqHz = 100m;
        vm.Scope.RunIdStepBenchmark();
        for (int i = 0; i < 12 && vm.Scope.IsBusy; i++)
        {
            StepSimAndTime(transport, fakeTime, 80);
        }
        Assert.Equal(EscProtocol.ScopeLen, vm.Scope.SampleCount);
        Assert.Contains("t_r", vm.Scope.Plot1Badge, StringComparison.Ordinal);
        SaveFrame(window, Path.Combine(PreviewDir, "tab4_scope_idstep_1280x720.png"));

        // 5) Tab 5: Non-selectable Spec Cards, Polyphonic Chime, Flash Sector 5, Position PID
        vm.SelectedTabIndex = 4;
        vm.TriggerEstop();
        StepSimAndTime(transport, fakeTime, 50);

        var opSpec = window.GetVisualDescendants().OfType<ItemsControl>().First(x => x.Name == "OperationalSpecList");
        var calSpec = window.GetVisualDescendants().OfType<ItemsControl>().First(x => x.Name == "CalibrationSpecList");
        Assert.False(opSpec.IsHitTestVisible);
        Assert.False(calSpec.IsHitTestVisible);
        Assert.Equal(6, vm.Utilities.TelemetryRows.Count);

        vm.Utilities.SaveFlash();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Contains("Đã lưu Flash", vm.Utilities.NvmStatusText, StringComparison.Ordinal);

        vm.Utilities.RunPerfBench();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Contains("OVR 0", vm.Utilities.PerfBenchText, StringComparison.Ordinal);

        vm.Position.ApplyPosPid();
        StepSimAndTime(transport, fakeTime, 50);

        vm.Utilities.PlayChime();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Contains("Đang phát", vm.Utilities.ChimeStatusText, StringComparison.Ordinal);
        SaveFrame(window, Path.Combine(PreviewDir, "tab5_utilities_1280x720.png"));

        // 6) Spacebar E-STOP shortcut + OVP Fault Latch & Recovery
        window.KeyPressQwerty(PhysicalKey.Space, RawInputModifiers.None);
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Equal(EscMode.Idle, vm.LastTelemetry!.Value.Mode);

        vm.StartMotor();
        vm.MockVbusVolts = 16.5m;
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Equal(EscMode.Fault, vm.LastTelemetry!.Value.Mode);
        Assert.True(vm.CanClearFault);

        vm.MockVbusVolts = 12.0m;
        vm.ClearFault();
        StepSimAndTime(transport, fakeTime, 50);
        Assert.Equal(EscMode.Idle, vm.LastTelemetry!.Value.Mode);
        Assert.False(vm.CanClearFault);

        window.Close();
    }

    private static void StepSimAndTime(EscTransport transport, FakeTimeProvider fakeTime, int dtMs)
    {
        transport.StepMock(dtMs);
        fakeTime.Advance(TimeSpan.FromMilliseconds(dtMs));
        Dispatcher.UIThread.RunJobs();
    }

    private static void SaveFrame(Window window, string path)
    {
        using var bmp = window.CaptureRenderedFrame();
        if (bmp is null)
        {
            return;
        }
        using var fs = File.Create(path);
        bmp.Save(fs, Avalonia.Media.Imaging.PngBitmapEncoderOptions.Default);
    }
}

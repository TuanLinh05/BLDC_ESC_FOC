using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Threading;
using Avalonia.VisualTree;
using EscStudio.Controls;
using EscStudio.Core;
using EscStudio.ViewModels;
using EscStudio.Views;
using Xunit;

namespace EscStudio.Tests;

public sealed class HeadlessWindowTests
{
    [Fact]
    public void No_Ai_Em_Or_En_Dashes_In_EscStudio_Sources()
    {
        string srcRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "EscStudio"));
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

    [AvaloniaFact]
    public void Window_Fits_700px_Without_Root_ScrollOverflow_And_AutoCalibs()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        using var vm = new MainViewModel(transport);
        var window = new MainWindow { DataContext = vm };

        window.Show();
        window.Width = 1280;
        window.Height = 700;
        Dispatcher.UIThread.RunJobs();

        // 3 tabs separated cleanly & zero ScrollViewer wrapping the main shell/control rail
        var tabs = window.FindControl<TabControl>("ViewTabs")!;
        Assert.Equal(3, tabs.ItemCount);

        bool anyShellScroll = window.GetVisualDescendants()
            .OfType<ScrollViewer>()
            .Any(sv => sv.FindAncestorOfType<ComboBox>() is null
                    && sv.FindAncestorOfType<TextBox>() is null);
        Assert.False(anyShellScroll);

        // Connect Mock & Auto Calib
        vm.SelectedPort = vm.Ports.First(p => p.PortId == EscTransport.MockPortId);
        vm.ConnectSelected();
        transport.SendCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600));
        Dispatcher.UIThread.RunJobs();

        Assert.True(vm.IsConnected);
        Assert.True(vm.CanRunCalibOrDrive);

        vm.StartAutoCalib();
        for (int i = 0; i < 28 && vm.AutoCalib.IsRunning; i++)
        {
            transport.StepMock(50);
            Dispatcher.UIThread.RunJobs();
        }
        Assert.False(vm.AutoCalib.IsRunning);
        Assert.NotNull(vm.AutoCalib.LastResult);
        Assert.Contains("105 mOhm", vm.RsText, StringComparison.Ordinal);

        Assert.False(vm.AutoCalib.IsRunning);
        Assert.Contains("105 mOhm", vm.RsText, StringComparison.Ordinal);
        Assert.Contains("895 uWb", vm.FluxText, StringComparison.Ordinal);

        // Collapsible Calibration card toggle
        Assert.True(vm.IsCalibExpanded);
        vm.ToggleCalibExpanded();
        Dispatcher.UIThread.RunJobs();
        Assert.False(vm.IsCalibExpanded);
        Assert.Contains("105 mOhm", vm.CalibCompactSummary, StringComparison.Ordinal);
        vm.ToggleCalibExpanded();
        Dispatcher.UIThread.RunJobs();
        Assert.True(vm.IsCalibExpanded);

        window.Close();
    }

    [AvaloniaFact]
    public void Full_6Step_Foc_Scope16kHz_DetailsTab_Estop_And_Snapshots()
    {
        using var transport = new EscTransport(enableBackgroundLoop: false);
        using var vm = new MainViewModel(transport);
        var window = new MainWindow { DataContext = vm };

        window.Show();
        window.Width = 1280;
        window.Height = 700;
        Dispatcher.UIThread.RunJobs();

        vm.SelectedPort = vm.Ports.First(p => p.PortId == EscTransport.MockPortId);
        vm.ConnectSelected();
        transport.SendCommand(EscProtocol.BuildLimit(10000, 9000, 15500, 600));
        Dispatcher.UIThread.RunJobs();

        vm.StartAutoCalib();
        for (int i = 0; i < 28 && vm.AutoCalib.IsRunning; i++)
        {
            transport.StepMock(50);
            Dispatcher.UIThread.RunJobs();
        }
        Assert.False(vm.AutoCalib.IsRunning);
        Assert.NotNull(vm.AutoCalib.LastResult);
        Assert.Contains("105 mOhm", vm.RsText, StringComparison.Ordinal);

        // 1) Run 6-Step BEMF RPM @ 3000
        vm.SelectAlgorithm("step6");
        vm.SelectControlMode("speed");
        vm.SetSetpoint(3000);
        vm.StartMotor();
        for (int i = 0; i < 30; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            transport.StepMock(50);
            Dispatcher.UIThread.RunJobs();
        }

        Assert.NotNull(vm.LastTelemetry);
        Assert.Equal(EscMode.Sensorless, vm.LastTelemetry!.Value.Mode);
        Assert.NotNull(vm.LastSensorless);
        Assert.Equal(SlState.Closed, vm.LastSensorless!.Value.State);
        Assert.Contains("Duty", vm.EffortTitle, StringComparison.Ordinal);

        // 2) Switch live to FOC Hybrid @ 2800 RPM
        vm.TriggerEstop();
        transport.StepMock(20);
        Dispatcher.UIThread.RunJobs();

        vm.SelectAlgorithm("foc");
        vm.SelectedObserver = vm.ObserverChoices.First(c => c.Mode == FocSensorMode.Hybrid);
        vm.SelectControlMode("speed");
        vm.SetSetpoint(2800);
        vm.StartMotor();
        for (int i = 0; i < 38; i++)
        {
            transport.SendCommand(EscProtocol.BuildPing());
            transport.StepMock(50);
            Dispatcher.UIThread.RunJobs();
        }

        Assert.Equal(EscMode.Foc, vm.LastTelemetry!.Value.Mode);
        Assert.NotNull(vm.LastFoc);
        Assert.Equal(FocState.ClosedRpm, vm.LastFoc!.Value.State);
        Assert.True(vm.LastFoc!.Value.ObsLocked);
        Assert.Equal(4, window.GetVisualDescendants().OfType<SeparatedPlotControl>().Count());

        // Render Tab 1 (Realtime 20 Hz) snapshot to D: preview directory
        string previewDir = @"D:\Antigravity\2026-12-07\esc_gui_preview";
        Directory.CreateDirectory(previewDir);
        SaveFrame(window, Path.Combine(previewDir, "avalonia_tab1_1280x700.png"));

        // 3) Tab 2: Capture 16 kHz Scope (4x coherent avg) + auto-repair test + snapshot
        vm.SelectedTabIndex = 1;
        vm.SelectedAvg = vm.AvgChoices.First(c => c.Avg == 4);
        Assert.Equal(ScopeTrigger.Theta0, vm.SelectedTrig.Trig);
        vm.CaptureScope();
        Dispatcher.UIThread.RunJobs();

        Assert.Equal(EscProtocol.ScopeLen, vm.ScopeSampleCount);
        Assert.DoesNotContain("--", vm.FftThdBadge, StringComparison.Ordinal);
        Assert.Contains("OVR:0", vm.IsrPerfText, StringComparison.Ordinal);

        vm.InjectDroppedScopeIndicesForTest(17, 128, 511);
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(EscProtocol.ScopeLen, vm.ScopeSampleCount);
        Assert.Contains("512/512", vm.ScopeStatusText, StringComparison.Ordinal);
        SaveFrame(window, Path.Combine(previewDir, "avalonia_tab2_scope_1280x700.png"));

        // 4) Tab 3: Non-selectable read-only specification panels + Collapsed Calib + snapshot
        vm.SelectedTabIndex = 2;
        vm.ToggleCalibExpanded();
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(5, vm.TelemetryRows.Count);
        Assert.Contains("2,", vm.TelemetryRows[0].MeasuredValue, StringComparison.Ordinal);
        Assert.Empty(window.GetVisualDescendants().OfType<TableView>());
        var opSpec = window.FindControl<ItemsControl>("OperationalSpecList")!;
        var calSpec = window.FindControl<ItemsControl>("CalibrationSpecList")!;
        Assert.False(opSpec.IsHitTestVisible);
        Assert.False(calSpec.IsHitTestVisible);
        SaveFrame(window, Path.Combine(previewDir, "avalonia_tab3_collapsed_1280x700.png"));

        // 5) Spacebar E-STOP shortcut + OVP Fault Latch & Recovery
        window.KeyPressQwerty(PhysicalKey.Space, RawInputModifiers.None);
        transport.StepMock(20);
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(EscMode.Idle, vm.LastTelemetry!.Value.Mode);

        vm.StartMotor();
        vm.MockVbusVolts = 16.5m;
        transport.StepMock(20);
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(EscMode.Fault, vm.LastTelemetry!.Value.Mode);
        Assert.True(vm.CanClearFault);

        vm.MockVbusVolts = 12.0m;
        vm.ClearFault();
        transport.StepMock(20);
        Dispatcher.UIThread.RunJobs();
        Assert.Equal(EscMode.Idle, vm.LastTelemetry!.Value.Mode);

        window.Close();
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

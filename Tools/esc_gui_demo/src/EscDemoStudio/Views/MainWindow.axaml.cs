using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using EscDemoStudio.ViewModels;

namespace EscDemoStudio.Views;

public sealed partial class MainWindow : Window
{
    public MainWindow()
    {
        InitializeComponent();
        AddHandler(KeyDownEvent, OnWindowTunnelKeyDown, RoutingStrategies.Tunnel);
    }

    protected override void OnClosing(WindowClosingEventArgs e)
    {
        if (DataContext is MainViewModel vm)
        {
            vm.Disconnect();
        }
        base.OnClosing(e);
    }

    private void OnWindowTunnelKeyDown(object? sender, KeyEventArgs e)
    {
        if (e.Key == Key.Space && DataContext is MainViewModel vm)
        {
            vm.TriggerEstop();
            e.Handled = true;
        }
    }
}

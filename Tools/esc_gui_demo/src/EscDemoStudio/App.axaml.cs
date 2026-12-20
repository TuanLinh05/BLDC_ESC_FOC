using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;
using EscDemoStudio.Core;
using EscDemoStudio.ViewModels;
using EscDemoStudio.Views;

namespace EscDemoStudio;

public sealed partial class App : Application
{
    private EscTransport? _transport;
    private MainViewModel? _mainViewModel;

    public override void Initialize()
    {
        AvaloniaXamlLoader.Load(this);
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            _transport = new EscTransport(enableBackgroundLoop: true);
            _mainViewModel = new MainViewModel(_transport);
            desktop.MainWindow = new MainWindow
            {
                DataContext = _mainViewModel,
            };
            desktop.Exit += (_, _) =>
            {
                _mainViewModel?.Disconnect();
                _mainViewModel?.Dispose();
                _transport?.Dispose();
            };
        }

        base.OnFrameworkInitializationCompleted();
    }
}

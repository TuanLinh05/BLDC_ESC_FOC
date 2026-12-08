using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;
using EscStudio.Core;
using EscStudio.ViewModels;
using EscStudio.Views;

namespace EscStudio;

public sealed partial class App : Application
{
    public override void Initialize()
    {
        AvaloniaXamlLoader.Load(this);
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var transport = new EscTransport(enableBackgroundLoop: true);
            var vm = new MainViewModel(transport);
            var mainWindow = new MainWindow
            {
                DataContext = vm,
            };
            desktop.MainWindow = mainWindow;
            desktop.Exit += (_, _) =>
            {
                vm.Disconnect();
                vm.Dispose();
                transport.Dispose();
            };
        }

        base.OnFrameworkInitializationCompleted();
    }
}

using Avalonia;
using Avalonia.Headless;

[assembly: AvaloniaTestApplication(typeof(EscDemoStudio.Tests.TestAppBuilder))]

namespace EscDemoStudio.Tests;

public sealed class TestAppBuilder
{
    public static AppBuilder BuildAvaloniaApp()
        => AppBuilder.Configure<App>()
            .UseSkia()
            .UseHarfBuzz()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions
            {
                UseHeadlessDrawing = false,
            });
}

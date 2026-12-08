using Avalonia;
using Avalonia.Headless;

[assembly: AvaloniaTestApplication(typeof(EscStudio.Tests.TestAppBuilder))]

namespace EscStudio.Tests;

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

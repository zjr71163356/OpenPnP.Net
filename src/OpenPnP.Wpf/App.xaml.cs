using System.Windows;
using Microsoft.Extensions.DependencyInjection;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Persistence;
using OpenPnP.Vision.Cameras;
using OpenPnP.Wpf.ViewModels;
using OpenPnP.Wpf.Views;

namespace OpenPnP.Wpf;

public partial class App : Application
{
    private ServiceProvider? _serviceProvider;

    protected override async void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);

        var configStore = new JsonConfigurationStore();
        var config = await configStore.LoadOrCreateDefaultAsync();

        var services = new ServiceCollection();
        services.AddSingleton<IConfigurationStore>(configStore);
        services.AddSingleton(config);
        services.AddSingleton<IDriver, SimulationDriver>();
        services.AddSingleton<ICamera>(sp =>
        {
            var driver = sp.GetRequiredService<IDriver>();
            return new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        });
        services.AddSingleton<IMachine, ReferenceMachine>();
        services.AddSingleton<MainViewModel>();
        services.AddSingleton<MainWindow>();

        _serviceProvider = services.BuildServiceProvider();

        var mainWindow = _serviceProvider.GetRequiredService<MainWindow>();
        MainWindow = mainWindow;
        mainWindow.Show();
    }

    protected override async void OnExit(ExitEventArgs e)
    {
        if (_serviceProvider is not null)
        {
            var machine = _serviceProvider.GetService<IMachine>();
            if (machine is not null)
            {
                await machine.DisposeAsync();
            }
            await _serviceProvider.DisposeAsync();
        }

        base.OnExit(e);
    }
}

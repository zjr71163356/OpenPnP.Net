using System.Windows;
using Microsoft.Extensions.DependencyInjection;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Diagnostics;
using OpenPnP.Importers;
using OpenPnP.JobEngine.Execution;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.JobEngine.Planning;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Persistence;
using OpenPnP.Scripting;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Calibration;
using OpenPnP.Vision.Cameras;
using OpenPnP.Wpf.Services;
using OpenPnP.Wpf.ViewModels;
using OpenPnP.Wpf.Views;

namespace OpenPnP.Wpf;

public partial class App : Application
{
    private ServiceProvider? _serviceProvider;

    protected override async void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);
        ShutdownMode = ShutdownMode.OnExplicitShutdown;

        try
        {
            var configStore = new JsonConfigurationStore();
            var config = await configStore.LoadOrCreateDefaultAsync();

            // 若旧版本配置（ConfigVersion < 2）仍是第一阶段的简笔画 PCB，自动升级为与原版 pnp-test.png 像素对齐的配置
            if (config.ConfigVersion < 2)
            {
                var upgraded = MachineConfiguration.CreateDefault();
                upgraded.GcodeDriver = config.GcodeDriver ?? upgraded.GcodeDriver;
                upgraded.AxisTransform = config.AxisTransform ?? upgraded.AxisTransform;
                config = upgraded;
                await configStore.SaveAsync(config);
            }

            if (config.Feeders.Count == 0)
            {
                config.Feeders = MachineConfiguration.CreateDefault().Feeders;
            }
            config.GcodeDriver ??= new GcodeDriverConfig();
            config.AxisTransform ??= new AxisTransformConfig();
            config.Calibration ??= new CalibrationConfig();

            var services = new ServiceCollection();
            services.AddSingleton<IConfigurationStore>(configStore);
            services.AddSingleton(config);

            // 可在线热切换驱动 & 相机
            services.AddSingleton<SwitchableDriver>();
            services.AddSingleton<IDriver>(sp => sp.GetRequiredService<SwitchableDriver>());

            services.AddSingleton<SwitchableCamera>(sp =>
            {
                var driver = sp.GetRequiredService<IDriver>();
                return new SwitchableCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
            });
            services.AddSingleton<ICamera>(sp => sp.GetRequiredService<SwitchableCamera>());

            services.AddSingleton<IMachine, ReferenceMachine>();

            // 视觉、供料、排程、作业状态机（带 WPF 异步恢复弹窗）、导入、诊断与 Roslyn 脚本引擎
            services.AddSingleton<FiducialLocator>();
            services.AddSingleton<BottomVisionAligner>();
            services.AddSingleton<PhysicalCalibrationService>();
            services.AddSingleton(sp => new FeederRegistry(config.Feeders));
            services.AddSingleton<TspJobPlanner>();
            services.AddSingleton<IJobErrorHandler, WpfJobErrorHandler>();
            services.AddSingleton<JobExecutionStateMachine>();
            services.AddSingleton<BoardImportService>();
            services.AddSingleton<DiagnosticsEngine>();
            services.AddSingleton<RoslynScriptEngine>();

            services.AddSingleton<MainViewModel>();
            services.AddSingleton<MainWindow>();

            _serviceProvider = services.BuildServiceProvider();

            var mainWindow = _serviceProvider.GetRequiredService<MainWindow>();
            MainWindow = mainWindow;
            ShutdownMode = ShutdownMode.OnMainWindowClose;
            mainWindow.Show();
        }
        catch (Exception ex)
        {
            MessageBox.Show($"OpenPnP.Net 启动失败:\n{ex}", "Startup Error", MessageBoxButton.OK, MessageBoxImage.Error);
            Shutdown(-1);
        }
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

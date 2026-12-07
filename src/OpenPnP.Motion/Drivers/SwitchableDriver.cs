using System.IO.Ports;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Motion.Axes;

namespace OpenPnP.Motion.Drivers;

public enum DriverMode
{
    Simulation,
    GcodeLoopback,
    GcodeSerial,
    GcodeTcp
}

/// <summary>
/// 可在线热切换驱动代理：在不重启机台与 UI 的前提下，支持在 Simulation / G-code(Loopback/Serial/TCP) 之间动态切换，
/// 统一应用非正交与反冲补偿配置，并对外暴露 G-code 原始收发终端接口。
/// </summary>
public sealed class SwitchableDriver : IDriver
{
    private readonly MachineConfiguration _config;
    private readonly SemaphoreSlim _switchLock = new(1, 1);
    private IDriver _inner;
    private DriverMode _mode;
    private int _disposed;

    public DriverMode ActiveMode => _mode;
    public string Name => _inner.Name;
    public bool IsEnabled => _inner.IsEnabled;
    public Location CurrentLocation => _inner.CurrentLocation;
    public bool SupportsRawGcode => _inner is GcodeAsyncDriver;

    public event Action<Location>? LocationChanged;
    public event Action<string>? GcodeTrafficLogged;
    public event Action<DriverMode>? DriverModeChanged;

    public SwitchableDriver(MachineConfiguration config)
    {
        _config = config;
        _mode = ParseMode(config.GcodeDriver.DriverMode);
        _inner = CreateInnerDriver(_mode);
        AttachInnerEvents(_inner);
    }

    public static string[] GetAvailableSerialPorts()
    {
        try
        {
            var ports = SerialPort.GetPortNames();
            Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
            return ports.Length > 0 ? ports : ["COM1", "COM3"];
        }
        catch
        {
            return ["COM1", "COM3"];
        }
    }

    public async Task SwitchModeAsync(DriverMode targetMode, CancellationToken ct = default)
    {
        await _switchLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            bool wasEnabled = _inner.IsEnabled;
            if (wasEnabled)
            {
                try { await _inner.SetEnabledAsync(false, ct).ConfigureAwait(false); } catch { }
            }

            DetachInnerEvents(_inner);
            await _inner.DisposeAsync().ConfigureAwait(false);

            _mode = targetMode;
            _config.GcodeDriver.DriverMode = targetMode.ToString();
            _inner = CreateInnerDriver(targetMode);
            AttachInnerEvents(_inner);

            GcodeTrafficLogged?.Invoke($"[DRIVER] Switched active driver -> {_inner.Name}");
            DriverModeChanged?.Invoke(targetMode);
            LocationChanged?.Invoke(_inner.CurrentLocation);
        }
        finally
        {
            _switchLock.Release();
        }
    }

    /// <summary>
    /// 将当前 MachineConfiguration.AxisTransform 参数实时应用到正在运行的 GcodeAsyncDriver。
    /// </summary>
    public void ApplyAxisTransformConfig()
    {
        if (_inner is GcodeAsyncDriver gcode)
        {
            ConfigureTransforms(gcode, _config.AxisTransform);
            GcodeTrafficLogged?.Invoke(
                $"[AXIS] Applied Scale({ _config.AxisTransform.ScaleX:F4}, {_config.AxisTransform.ScaleY:F4}), " +
                $"SkewXY={_config.AxisTransform.SkewXY:F5}, Backlash=({_config.AxisTransform.BacklashXMm:F3}, {_config.AxisTransform.BacklashYMm:F3})mm");
        }
    }

    public async Task<IReadOnlyList<string>> SendRawGcodeAsync(string gcodeLine, CancellationToken ct = default)
    {
        if (string.IsNullOrWhiteSpace(gcodeLine))
        {
            return [];
        }

        if (_inner is GcodeAsyncDriver gcode)
        {
            if (!gcode.IsEnabled)
            {
                await gcode.SetEnabledAsync(true, ct).ConfigureAwait(false);
            }
            return await gcode.SendCommandAsync(gcodeLine, ct).ConfigureAwait(false);
        }

        GcodeTrafficLogged?.Invoke($">> [SIM-ECHO] {gcodeLine.Trim()}");
        GcodeTrafficLogged?.Invoke("<< ok (SimulationDriver does not execute raw G-code; switch to GcodeLoopback/Serial/TCP)");
        return ["ok"];
    }

    public Task SetEnabledAsync(bool enabled, CancellationToken ct = default) =>
        _inner.SetEnabledAsync(enabled, ct);

    public Task HomeAsync(CancellationToken ct = default) =>
        _inner.HomeAsync(ct);

    public Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default) =>
        _inner.MoveToAsync(target, speedFactor, ct);

    public Task WaitForCompletionAsync(CancellationToken ct = default) =>
        _inner.WaitForCompletionAsync(ct);

    public Task EmergencyStopAsync() =>
        _inner.EmergencyStopAsync();

    private IDriver CreateInnerDriver(DriverMode mode)
    {
        switch (mode)
        {
            case DriverMode.GcodeLoopback:
            {
                var driver = new GcodeAsyncDriver(_config, new LoopbackGcodeTransport(simulatedLatencyMs: 8));
                ConfigureTransforms(driver, _config.AxisTransform);
                return driver;
            }
            case DriverMode.GcodeSerial:
            {
                var transport = new SerialGcodeTransport(_config.GcodeDriver.SerialPortName, _config.GcodeDriver.BaudRate);
                var driver = new GcodeAsyncDriver(_config, transport);
                ConfigureTransforms(driver, _config.AxisTransform);
                return driver;
            }
            case DriverMode.GcodeTcp:
            {
                var transport = new TcpGcodeTransport(_config.GcodeDriver.TcpHost, _config.GcodeDriver.TcpPort);
                var driver = new GcodeAsyncDriver(_config, transport);
                ConfigureTransforms(driver, _config.AxisTransform);
                return driver;
            }
            default:
                return new SimulationDriver(_config);
        }
    }

    private static void ConfigureTransforms(GcodeAsyncDriver driver, AxisTransformConfig cfg)
    {
        if (driver.TransformPipeline.Transforms.FirstOrDefault() is LinearOrthogonalityTransform existing)
        {
            existing.ScaleX = cfg.ScaleX;
            existing.ScaleY = cfg.ScaleY;
            existing.SkewXY = cfg.SkewXY;
            existing.OffsetX = cfg.OffsetX;
            existing.OffsetY = cfg.OffsetY;
        }
        else
        {
            driver.TransformPipeline.Add(new LinearOrthogonalityTransform
            {
                ScaleX = cfg.ScaleX,
                ScaleY = cfg.ScaleY,
                SkewXY = cfg.SkewXY,
                OffsetX = cfg.OffsetX,
                OffsetY = cfg.OffsetY
            });
        }

        driver.BacklashCompensator.BacklashXMm = cfg.BacklashXMm;
        driver.BacklashCompensator.BacklashYMm = cfg.BacklashYMm;
    }

    private void AttachInnerEvents(IDriver driver)
    {
        driver.LocationChanged += OnInnerLocationChanged;
        if (driver is GcodeAsyncDriver gcode)
        {
            gcode.GcodeTrafficLogged += OnInnerGcodeTraffic;
        }
    }

    private void DetachInnerEvents(IDriver driver)
    {
        driver.LocationChanged -= OnInnerLocationChanged;
        if (driver is GcodeAsyncDriver gcode)
        {
            gcode.GcodeTrafficLogged -= OnInnerGcodeTraffic;
        }
    }

    private void OnInnerLocationChanged(Location loc) => LocationChanged?.Invoke(loc);
    private void OnInnerGcodeTraffic(string line) => GcodeTrafficLogged?.Invoke(line);

    private static DriverMode ParseMode(string? text) =>
        Enum.TryParse<DriverMode>(text, ignoreCase: true, out var parsed)
            ? parsed
            : DriverMode.Simulation;

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        DetachInnerEvents(_inner);
        await _inner.DisposeAsync().ConfigureAwait(false);
        _switchLock.Dispose();
    }
}

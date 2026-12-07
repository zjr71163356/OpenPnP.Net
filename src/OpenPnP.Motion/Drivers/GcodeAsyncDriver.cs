using System.Globalization;
using System.Threading.Channels;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Motion.Axes;

namespace OpenPnP.Motion.Drivers;

public sealed record GcodePacket(
    string CommandLine,
    bool ExpectOk,
    CancellationToken CallerToken,
    TaskCompletionSource<IReadOnlyList<string>> Completion);

/// <summary>
/// 基于双 Channel&lt;T&gt;（TX发送管道 + RX回包管道）的异步 G-code 驱动：
/// 支持轴变换链校正、反冲补偿路径拆解、指令超时检测以及高优先级 M112 急停旁路。
/// </summary>
public sealed class GcodeAsyncDriver : IDriver
{
    private readonly IGcodeTransport _transport;
    private readonly GcodeDriverConfig _driverConfig;
    private readonly Dictionary<AxisType, ReferenceControllerAxis> _axes;
    private readonly Channel<GcodePacket> _txChannel;
    private readonly Channel<string> _rxChannel;
    private readonly CancellationTokenSource _disposeCts = new();
    private readonly object _stateLock = new();
    private CancellationTokenSource _activeCts = new();
    private Task? _txLoopTask;
    private Task? _rxLoopTask;
    private Location _currentLocation;
    private bool _isEnabled;
    private int _disposed;

    public string Name => $"GcodeAsyncDriver [{_transport.Description}]";
    public AxisTransformPipeline TransformPipeline { get; } = new();
    public BacklashCompensator BacklashCompensator { get; } = new();

    public bool IsEnabled
    {
        get { lock (_stateLock) return _isEnabled; }
    }

    public Location CurrentLocation
    {
        get { lock (_stateLock) return _currentLocation; }
    }

    public event Action<Location>? LocationChanged;
    public event Action<string>? GcodeTrafficLogged;

    public GcodeAsyncDriver(
        MachineConfiguration configuration,
        IGcodeTransport transport)
    {
        _transport = transport;
        _driverConfig = configuration.GcodeDriver;
        _axes = BuildAxes(configuration);
        _currentLocation = new Location(
            _axes[AxisType.X].HomeCoordinate,
            _axes[AxisType.Y].HomeCoordinate,
            _axes[AxisType.Z].HomeCoordinate,
            _axes[AxisType.Rotation].HomeCoordinate);

        _txChannel = Channel.CreateBounded<GcodePacket>(new BoundedChannelOptions(64)
        {
            FullMode = BoundedChannelFullMode.Wait,
            SingleReader = true,
            SingleWriter = false
        });

        _rxChannel = Channel.CreateUnbounded<string>(new UnboundedChannelOptions
        {
            SingleReader = true,
            SingleWriter = true
        });
    }

    private static Dictionary<AxisType, ReferenceControllerAxis> BuildAxes(MachineConfiguration config)
    {
        var defaults = MachineConfiguration.CreateDefault().Axes;
        AxisConfig Find(string letter) =>
            config.Axes.FirstOrDefault(a => a.Letter.Equals(letter, StringComparison.OrdinalIgnoreCase))
            ?? defaults.First(a => a.Letter.Equals(letter, StringComparison.OrdinalIgnoreCase));

        return new Dictionary<AxisType, ReferenceControllerAxis>
        {
            [AxisType.X] = new(Find("X"), AxisType.X),
            [AxisType.Y] = new(Find("Y"), AxisType.Y),
            [AxisType.Z] = new(Find("Z"), AxisType.Z),
            [AxisType.Rotation] = new(Find("C"), AxisType.Rotation)
        };
    }

    public async Task SetEnabledAsync(bool enabled, CancellationToken ct = default)
    {
        if (enabled)
        {
            if (!_transport.IsConnected)
            {
                await _transport.ConnectAsync(ct).ConfigureAwait(false);
                StartBackgroundLoops();
            }

            lock (_stateLock)
            {
                _isEnabled = true;
                if (_activeCts.IsCancellationRequested)
                {
                    _activeCts.Dispose();
                    _activeCts = new CancellationTokenSource();
                }
            }

            await SendCommandAsync(_driverConfig.EnableCommand, ct).ConfigureAwait(false);
        }
        else
        {
            if (_transport.IsConnected)
            {
                try
                {
                    await SendCommandAsync(_driverConfig.DisableCommand, ct).ConfigureAwait(false);
                }
                catch
                {
                    // 关闭使能时忽略通信异常
                }
            }

            lock (_stateLock)
            {
                _isEnabled = false;
                if (!_activeCts.IsCancellationRequested)
                {
                    _activeCts.Cancel();
                }
            }
        }
    }

    public async Task HomeAsync(CancellationToken ct = default)
    {
        EnsureEnabled();
        await SendCommandAsync(_driverConfig.HomeCommand, ct).ConfigureAwait(false);
        await SendCommandAsync("M400", ct).ConfigureAwait(false);

        var homeLoc = new Location(
            _axes[AxisType.X].HomeCoordinate,
            _axes[AxisType.Y].HomeCoordinate,
            _axes[AxisType.Z].HomeCoordinate,
            _axes[AxisType.Rotation].HomeCoordinate);

        UpdateLogicalLocation(homeLoc);
    }

    public async Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default)
    {
        EnsureEnabled();
        var logicalTarget = target.ConvertTo(LengthUnit.Millimeters);
        ValidateSoftLimits(logicalTarget);

        // 反冲补偿路径规划（可能拆成 [过冲点, 目标点]）
        var waypoints = BacklashCompensator.PlanWaypoints(CurrentLocation, logicalTarget);
        double feedRateMmMin = Math.Clamp(speedFactor, 0.05, 5.0) * _axes[AxisType.X].MaxFeedRateMmPerSec * 60.0;

        foreach (var wp in waypoints)
        {
            var raw = TransformPipeline.ToRaw(wp);
            string gcode = string.Format(
                CultureInfo.InvariantCulture,
                "G0 X{0:F3} Y{1:F3} Z{2:F3} C{3:F3} F{4:F0}",
                raw.X, raw.Y, raw.Z, raw.Rotation, feedRateMmMin);

            await SendCommandAsync(gcode, ct).ConfigureAwait(false);
            UpdateLogicalLocation(wp);
        }
    }

    public async Task<IReadOnlyList<string>> SendCommandAsync(string gcodeLine, CancellationToken ct = default)
    {
        if (!_transport.IsConnected)
        {
            throw new InvalidOperationException("G-code transport is not connected.");
        }

        var tcs = new TaskCompletionSource<IReadOnlyList<string>>(TaskCreationOptions.RunContinuationsAsynchronously);
        var packet = new GcodePacket(gcodeLine.Trim(), ExpectOk: true, ct, tcs);
        await _txChannel.Writer.WriteAsync(packet, ct).ConfigureAwait(false);
        return await tcs.Task.ConfigureAwait(false);
    }

    public async Task EmergencyStopAsync()
    {
        lock (_stateLock)
        {
            _isEnabled = false;
            if (!_activeCts.IsCancellationRequested)
            {
                _activeCts.Cancel();
            }
        }

        while (_txChannel.Reader.TryRead(out var pending))
        {
            pending.Completion.TrySetCanceled();
        }

        // 高优先级直写急停指令（不进队列）
        if (_transport.IsConnected)
        {
            try
            {
                GcodeTrafficLogged?.Invoke($">> [E-STOP] {_driverConfig.EStopCommand}");
                await _transport.WriteLineAsync(_driverConfig.EStopCommand).ConfigureAwait(false);
            }
            catch
            {
                // Ignore transport failure during E-Stop
            }
        }
    }

    private void StartBackgroundLoops()
    {
        if (_rxLoopTask is null)
        {
            _rxLoopTask = Task.Run(RxReaderLoopAsync);
        }
        if (_txLoopTask is null)
        {
            _txLoopTask = Task.Run(TxWriterLoopAsync);
        }
    }

    private async Task RxReaderLoopAsync()
    {
        try
        {
            while (!_disposeCts.Token.IsCancellationRequested && _transport.IsConnected)
            {
                var line = await _transport.ReadLineAsync(_disposeCts.Token).ConfigureAwait(false);
                if (line is null)
                {
                    break;
                }

                string trimmed = line.Trim();
                if (trimmed.Length == 0) continue;

                GcodeTrafficLogged?.Invoke($"<< {trimmed}");
                await _rxChannel.Writer.WriteAsync(trimmed, _disposeCts.Token).ConfigureAwait(false);
            }
        }
        catch (OperationCanceledException)
        {
        }
        catch (Exception ex)
        {
            GcodeTrafficLogged?.Invoke($"[RX ERROR] {ex.Message}");
        }
    }

    private async Task TxWriterLoopAsync()
    {
        try
        {
            await foreach (var packet in _txChannel.Reader.ReadAllAsync(_disposeCts.Token).ConfigureAwait(false))
            {
                CancellationToken activeToken;
                lock (_stateLock) activeToken = _activeCts.Token;

                using var timeoutCts = new CancellationTokenSource(_driverConfig.CommandTimeoutMs);
                using var linked = CancellationTokenSource.CreateLinkedTokenSource(
                    _disposeCts.Token, activeToken, packet.CallerToken, timeoutCts.Token);

                try
                {
                    GcodeTrafficLogged?.Invoke($">> {packet.CommandLine}");
                    await _transport.WriteLineAsync(packet.CommandLine, linked.Token).ConfigureAwait(false);

                    var responses = new List<string>();
                    if (packet.ExpectOk)
                    {
                        while (true)
                        {
                            var reply = await _rxChannel.Reader.ReadAsync(linked.Token).ConfigureAwait(false);
                            responses.Add(reply);

                            if (reply.StartsWith("ok", StringComparison.OrdinalIgnoreCase))
                            {
                                break;
                            }

                            if (reply.StartsWith("error", StringComparison.OrdinalIgnoreCase) ||
                                reply.StartsWith("!!", StringComparison.OrdinalIgnoreCase))
                            {
                                throw new IOException($"Controller error for '{packet.CommandLine}': {reply}");
                            }
                        }
                    }

                    packet.Completion.TrySetResult(responses);
                }
                catch (OperationCanceledException) when (timeoutCts.IsCancellationRequested)
                {
                    packet.Completion.TrySetException(
                        new TimeoutException($"G-code command '{packet.CommandLine}' timed out after {_driverConfig.CommandTimeoutMs}ms."));
                }
                catch (OperationCanceledException)
                {
                    packet.Completion.TrySetCanceled();
                }
                catch (Exception ex)
                {
                    packet.Completion.TrySetException(ex);
                }
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private void ValidateSoftLimits(Location loc)
    {
        _axes[AxisType.X].ValidateCoordinate(loc.X);
        _axes[AxisType.Y].ValidateCoordinate(loc.Y);
        _axes[AxisType.Z].ValidateCoordinate(loc.Z);
        _axes[AxisType.Rotation].ValidateCoordinate(loc.Rotation);
    }

    private void UpdateLogicalLocation(Location loc)
    {
        lock (_stateLock)
        {
            _currentLocation = loc;
            _axes[AxisType.X].Coordinate = loc.X;
            _axes[AxisType.Y].Coordinate = loc.Y;
            _axes[AxisType.Z].Coordinate = loc.Z;
            _axes[AxisType.Rotation].Coordinate = loc.Rotation;
        }
        LocationChanged?.Invoke(loc);
    }

    private void EnsureEnabled()
    {
        if (!IsEnabled)
        {
            throw new InvalidOperationException("GcodeAsyncDriver is disabled.");
        }
    }

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _txChannel.Writer.TryComplete();
        _rxChannel.Writer.TryComplete();
        _disposeCts.Cancel();
        lock (_stateLock) _activeCts.Cancel();

        await _transport.DisposeAsync().ConfigureAwait(false);

        if (_txLoopTask is not null)
        {
            try { await _txLoopTask.ConfigureAwait(false); } catch { }
        }
        if (_rxLoopTask is not null)
        {
            try { await _rxLoopTask.ConfigureAwait(false); } catch { }
        }

        _disposeCts.Dispose();
        _activeCts.Dispose();
    }
}

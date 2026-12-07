using System.Globalization;
using System.Text.RegularExpressions;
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
/// 支持轴变换链校正、反冲补偿路径拆解、M114 正则解析真实坐标同步、心跳保活与断线自动重连、以及高优先级 M112 急停旁路。
/// </summary>
public sealed class GcodeAsyncDriver : IDriver
{
    // 兼容 Marlin / Smoothieware / RepRap 多种 M114 坐标回包格式，如 "X:100.250 Y:50.500 Z:-12.000 C:45.000"
    private static readonly Regex M114PositionRegex = new(
        @"X:(?<x>[+-]?\d+(?:\.\d+)?)\s+Y:(?<y>[+-]?\d+(?:\.\d+)?)\s+Z:(?<z>[+-]?\d+(?:\.\d+)?)(?:\s+(?:C|A|E):(?<c>[+-]?\d+(?:\.\d+)?))?",
        RegexOptions.IgnoreCase | RegexOptions.Compiled);

    private readonly IGcodeTransport _transport;
    private readonly GcodeDriverConfig _driverConfig;
    private readonly Dictionary<AxisType, ReferenceControllerAxis> _axes;
    private readonly Channel<GcodePacket> _txChannel;
    private readonly Channel<string> _rxChannel;
    private readonly CancellationTokenSource _disposeCts = new();
    private readonly SemaphoreSlim _reconnectLock = new(1, 1);
    private readonly object _stateLock = new();
    private CancellationTokenSource _activeCts = new();
    private Task? _txLoopTask;
    private Task? _rxLoopTask;
    private Task? _heartbeatTask;
    private Location _currentLocation;
    private bool _isEnabled;
    private bool _isConnected;
    private int _disposed;

    public string Name => $"GcodeAsyncDriver [{_transport.Description}]";
    public AxisTransformPipeline TransformPipeline { get; } = new();
    public BacklashCompensator BacklashCompensator { get; } = new();

    public bool EnableHeartbeat { get; set; } = false;
    public int HeartbeatIntervalMs { get; set; } = 3000;
    public int MaxReconnectAttempts { get; set; } = 3;
    public int ReconnectDelayMs { get; set; } = 200;
    public bool AutoReconnect { get; set; } = true;

    public bool IsConnected
    {
        get { lock (_stateLock) return _isConnected && _transport.IsConnected; }
    }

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
    public event Action<bool>? ConnectionStateChanged;
    public event Action<int>? ReconnectAttempted;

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
                SetConnected(true);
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

    /// <summary>
    /// 下发 M114 并通过正则解析下位机真实物理坐标，经 TransformPipeline.ToLogical 逆变换后同步到上位机状态。
    /// </summary>
    public async Task<Location> SyncPositionAsync(CancellationToken ct = default)
    {
        var lines = await SendCommandAsync("M114", ct).ConfigureAwait(false);
        foreach (var line in lines)
        {
            if (TryParseM114Response(line, out var rawLoc))
            {
                var logical = TransformPipeline.ToLogical(rawLoc);
                UpdateLogicalLocation(logical);
                return logical;
            }
        }

        throw new FormatException($"Failed to parse M114 response: [{string.Join(" | ", lines)}]");
    }

    public static bool TryParseM114Response(string line, out Location rawLocation)
    {
        var match = M114PositionRegex.Match(line);
        if (!match.Success)
        {
            rawLocation = Location.Zero;
            return false;
        }

        double x = double.Parse(match.Groups["x"].Value, CultureInfo.InvariantCulture);
        double y = double.Parse(match.Groups["y"].Value, CultureInfo.InvariantCulture);
        double z = double.Parse(match.Groups["z"].Value, CultureInfo.InvariantCulture);
        double c = match.Groups["c"].Success
            ? double.Parse(match.Groups["c"].Value, CultureInfo.InvariantCulture)
            : 0.0;

        rawLocation = new Location(x, y, z, Location.NormalizeAngle(c), LengthUnit.Millimeters);
        return true;
    }

    public async Task<IReadOnlyList<string>> SendCommandAsync(string gcodeLine, CancellationToken ct = default)
    {
        if (!_transport.IsConnected)
        {
            if (AutoReconnect && IsEnabled)
            {
                bool reconnected = await TryReconnectAsync(ct).ConfigureAwait(false);
                if (!reconnected)
                {
                    throw new IOException("G-code transport disconnected and auto-reconnect failed.");
                }
            }
            else
            {
                throw new InvalidOperationException("G-code transport is not connected.");
            }
        }

        var tcs = new TaskCompletionSource<IReadOnlyList<string>>(TaskCreationOptions.RunContinuationsAsynchronously);
        var packet = new GcodePacket(gcodeLine.Trim(), ExpectOk: true, ct, tcs);
        await _txChannel.Writer.WriteAsync(packet, ct).ConfigureAwait(false);
        return await tcs.Task.ConfigureAwait(false);
    }

    public async Task WaitForCompletionAsync(CancellationToken ct = default)
    {
        EnsureEnabled();
        await SendCommandAsync("M400", ct).ConfigureAwait(false);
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

        if (_transport.IsConnected)
        {
            try
            {
                GcodeTrafficLogged?.Invoke($">> [E-STOP] {_driverConfig.EStopCommand}");
                await _transport.WriteLineAsync(_driverConfig.EStopCommand).ConfigureAwait(false);
            }
            catch
            {
            }
        }
    }

    private void StartBackgroundLoops()
    {
        if (_rxLoopTask is null || _rxLoopTask.IsCompleted)
        {
            _rxLoopTask = Task.Run(RxReaderLoopAsync);
        }
        if (_txLoopTask is null || _txLoopTask.IsCompleted)
        {
            _txLoopTask = Task.Run(TxWriterLoopAsync);
        }
        if (EnableHeartbeat && (_heartbeatTask is null || _heartbeatTask.IsCompleted))
        {
            _heartbeatTask = Task.Run(HeartbeatLoopAsync);
        }
    }

    private async Task HeartbeatLoopAsync()
    {
        using var timer = new PeriodicTimer(TimeSpan.FromMilliseconds(Math.Max(200, HeartbeatIntervalMs)));
        try
        {
            while (await timer.WaitForNextTickAsync(_disposeCts.Token).ConfigureAwait(false))
            {
                if (!IsEnabled) continue;

                try
                {
                    await SyncPositionAsync(_disposeCts.Token).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    GcodeTrafficLogged?.Invoke($"[HEARTBEAT WARN] {ex.Message}");
                    if (AutoReconnect)
                    {
                        await TryReconnectAsync(_disposeCts.Token).ConfigureAwait(false);
                    }
                }
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private async Task RxReaderLoopAsync()
    {
        try
        {
            while (!_disposeCts.Token.IsCancellationRequested)
            {
                if (!_transport.IsConnected)
                {
                    SetConnected(false);
                    if (AutoReconnect && IsEnabled)
                    {
                        bool ok = await TryReconnectAsync(_disposeCts.Token).ConfigureAwait(false);
                        if (!ok) break;
                        continue;
                    }
                    break;
                }

                string? line;
                try
                {
                    line = await _transport.ReadLineAsync(_disposeCts.Token).ConfigureAwait(false);
                }
                catch (IOException ex)
                {
                    GcodeTrafficLogged?.Invoke($"[RX DISCONNECT] {ex.Message}");
                    line = null;
                }

                if (line is null)
                {
                    SetConnected(false);
                    if (AutoReconnect && IsEnabled && !_disposeCts.Token.IsCancellationRequested)
                    {
                        bool ok = await TryReconnectAsync(_disposeCts.Token).ConfigureAwait(false);
                        if (ok) continue;
                    }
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

    public async Task<bool> TryReconnectAsync(CancellationToken ct = default)
    {
        await _reconnectLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            if (_transport.IsConnected)
            {
                SetConnected(true);
                return true;
            }

            for (int attempt = 1; attempt <= Math.Max(1, MaxReconnectAttempts); attempt++)
            {
                ct.ThrowIfCancellationRequested();
                ReconnectAttempted?.Invoke(attempt);
                GcodeTrafficLogged?.Invoke($"[RECONNECT] Attempt {attempt}/{MaxReconnectAttempts} to {_transport.Description}...");

                try
                {
                    await _transport.DisconnectAsync().ConfigureAwait(false);
                    await _transport.ConnectAsync(ct).ConfigureAwait(false);
                    SetConnected(true);
                    GcodeTrafficLogged?.Invoke($"[RECONNECT OK] Restored link to {_transport.Description}.");
                    return true;
                }
                catch (Exception ex)
                {
                    GcodeTrafficLogged?.Invoke($"[RECONNECT FAIL] Attempt {attempt}: {ex.Message}");
                    if (attempt < MaxReconnectAttempts)
                    {
                        await Task.Delay(ReconnectDelayMs * attempt, ct).ConfigureAwait(false);
                    }
                }
            }

            SetConnected(false);
            return false;
        }
        finally
        {
            _reconnectLock.Release();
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

    private void SetConnected(bool connected)
    {
        bool changed;
        lock (_stateLock)
        {
            changed = _isConnected != connected;
            _isConnected = connected;
        }
        if (changed)
        {
            ConnectionStateChanged?.Invoke(connected);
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

        if (_heartbeatTask is not null)
        {
            try { await _heartbeatTask.ConfigureAwait(false); } catch { }
        }
        if (_txLoopTask is not null)
        {
            try { await _txLoopTask.ConfigureAwait(false); } catch { }
        }
        if (_rxLoopTask is not null)
        {
            try { await _rxLoopTask.ConfigureAwait(false); } catch { }
        }

        _reconnectLock.Dispose();
        _disposeCts.Dispose();
        _activeCts.Dispose();
    }
}

using System.Threading.Channels;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Motion.Axes;

namespace OpenPnP.Motion.Drivers;

public enum MotionCommandKind
{
    Home,
    MoveTo
}

public sealed record MotionCommand(
    MotionCommandKind Kind,
    Location Target,
    double SpeedFactor,
    CancellationToken CallerToken,
    TaskCompletionSource Completion);

/// <summary>
/// 基于有界 Channel&lt;MotionCommand&gt; 的仿真异步运动驱动。
/// 完整模拟插补运动耗时、软限位校验、实时坐标回报以及急停瞬间中断。
/// </summary>
public sealed class SimulationDriver : IDriver
{
    private readonly Channel<MotionCommand> _commandChannel;
    private readonly Dictionary<AxisType, ReferenceControllerAxis> _axes;
    private readonly CancellationTokenSource _disposeCts = new();
    private readonly object _stateLock = new();
    private CancellationTokenSource _activeMotionCts = new();
    private readonly Task _consumerTask;
    private Location _currentLocation;
    private bool _isEnabled;
    private int _disposed;

    public string Name => "Simulation Async Driver (Channel<T>)";
    public bool IsEnabled
    {
        get { lock (_stateLock) return _isEnabled; }
    }

    public Location CurrentLocation
    {
        get { lock (_stateLock) return _currentLocation; }
    }

    public event Action<Location>? LocationChanged;

    public SimulationDriver(MachineConfiguration configuration)
    {
        _axes = BuildAxes(configuration);
        _currentLocation = new Location(
            _axes[AxisType.X].HomeCoordinate,
            _axes[AxisType.Y].HomeCoordinate,
            _axes[AxisType.Z].HomeCoordinate,
            _axes[AxisType.Rotation].HomeCoordinate);

        _commandChannel = Channel.CreateBounded<MotionCommand>(new BoundedChannelOptions(32)
        {
            FullMode = BoundedChannelFullMode.Wait,
            SingleReader = true,
            SingleWriter = false
        });

        _consumerTask = Task.Run(ProcessCommandsLoopAsync);
    }

    private static Dictionary<AxisType, ReferenceControllerAxis> BuildAxes(MachineConfiguration config)
    {
        var defaults = MachineConfiguration.CreateDefault().Axes;
        AxisConfig Find(string letter, AxisType fallbackType) =>
            config.Axes.FirstOrDefault(a => a.Letter.Equals(letter, StringComparison.OrdinalIgnoreCase))
            ?? defaults.First(a => a.Letter.Equals(letter, StringComparison.OrdinalIgnoreCase));

        return new Dictionary<AxisType, ReferenceControllerAxis>
        {
            [AxisType.X] = new(Find("X", AxisType.X), AxisType.X),
            [AxisType.Y] = new(Find("Y", AxisType.Y), AxisType.Y),
            [AxisType.Z] = new(Find("Z", AxisType.Z), AxisType.Z),
            [AxisType.Rotation] = new(Find("C", AxisType.Rotation), AxisType.Rotation)
        };
    }

    public IAxis GetAxis(AxisType type) => _axes[type];

    public Task SetEnabledAsync(bool enabled, CancellationToken ct = default)
    {
        lock (_stateLock)
        {
            _isEnabled = enabled;
            if (enabled && _activeMotionCts.IsCancellationRequested)
            {
                _activeMotionCts.Dispose();
                _activeMotionCts = new CancellationTokenSource();
            }
            else if (!enabled)
            {
                _activeMotionCts.Cancel();
            }
        }

        return Task.CompletedTask;
    }

    public Task HomeAsync(CancellationToken ct = default)
    {
        EnsureEnabled();
        var homeTarget = new Location(
            _axes[AxisType.X].HomeCoordinate,
            _axes[AxisType.Y].HomeCoordinate,
            _axes[AxisType.Z].HomeCoordinate,
            _axes[AxisType.Rotation].HomeCoordinate);

        return EnqueueAsync(MotionCommandKind.Home, homeTarget, 1.0, ct);
    }

    public Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default)
    {
        EnsureEnabled();
        var mm = target.ConvertTo(LengthUnit.Millimeters);
        _axes[AxisType.X].ValidateCoordinate(mm.X);
        _axes[AxisType.Y].ValidateCoordinate(mm.Y);
        _axes[AxisType.Z].ValidateCoordinate(mm.Z);
        _axes[AxisType.Rotation].ValidateCoordinate(mm.Rotation);

        return EnqueueAsync(MotionCommandKind.MoveTo, mm, Math.Clamp(speedFactor, 0.05, 5.0), ct);
    }

    public Task WaitForCompletionAsync(CancellationToken ct = default) => Task.CompletedTask;

    public Task EmergencyStopAsync()
    {
        lock (_stateLock)
        {
            _isEnabled = false;
            if (!_activeMotionCts.IsCancellationRequested)
            {
                _activeMotionCts.Cancel();
            }
        }

        // 清空等待队列中的未执行指令，避免恢复使能后意外移动
        while (_commandChannel.Reader.TryRead(out var pending))
        {
            pending.Completion.TrySetCanceled();
        }

        return Task.CompletedTask;
    }

    private Task EnqueueAsync(MotionCommandKind kind, Location target, double speedFactor, CancellationToken ct)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var command = new MotionCommand(kind, target, speedFactor, ct, tcs);

        return SendAndAwaitAsync(command, ct);
    }

    private async Task SendAndAwaitAsync(MotionCommand command, CancellationToken ct)
    {
        await _commandChannel.Writer.WriteAsync(command, ct).ConfigureAwait(false);
        await command.Completion.Task.ConfigureAwait(false);
    }

    private async Task ProcessCommandsLoopAsync()
    {
        try
        {
            await foreach (var cmd in _commandChannel.Reader.ReadAllAsync(_disposeCts.Token).ConfigureAwait(false))
            {
                CancellationToken motionToken;
                lock (_stateLock)
                {
                    if (!_isEnabled)
                    {
                        cmd.Completion.TrySetCanceled();
                        continue;
                    }
                    motionToken = _activeMotionCts.Token;
                }

                using var linkedCts = CancellationTokenSource.CreateLinkedTokenSource(
                    _disposeCts.Token, motionToken, cmd.CallerToken);

                try
                {
                    await ExecuteInterpolatedMoveAsync(cmd.Target, cmd.SpeedFactor, linkedCts.Token)
                        .ConfigureAwait(false);
                    cmd.Completion.TrySetResult();
                }
                catch (OperationCanceledException)
                {
                    cmd.Completion.TrySetCanceled(linkedCts.Token);
                }
                catch (Exception ex)
                {
                    cmd.Completion.TrySetException(ex);
                }
            }
        }
        catch (OperationCanceledException)
        {
            // Normal shutdown
        }
    }

    private async Task ExecuteInterpolatedMoveAsync(Location target, double speedFactor, CancellationToken ct)
    {
        var start = CurrentLocation;
        double dx = target.X - start.X;
        double dy = target.Y - start.Y;
        double dz = target.Z - start.Z;
        double dc = target.Rotation - start.Rotation;

        double xyDist = Math.Sqrt(dx * dx + dy * dy);
        double tXy = xyDist / (_axes[AxisType.X].MaxFeedRateMmPerSec * speedFactor);
        double tZ = Math.Abs(dz) / (_axes[AxisType.Z].MaxFeedRateMmPerSec * speedFactor);
        double tC = Math.Abs(dc) / (_axes[AxisType.Rotation].MaxFeedRateMmPerSec * speedFactor);

        double durationSec = Math.Max(Math.Max(tXy, tZ), tC);
        if (durationSec < 0.005)
        {
            UpdateLocation(target);
            return;
        }

        const int stepMs = 15;
        int steps = Math.Max(1, (int)Math.Ceiling(durationSec * 1000.0 / stepMs));

        for (int i = 1; i <= steps; i++)
        {
            ct.ThrowIfCancellationRequested();
            await Task.Delay(stepMs, ct).ConfigureAwait(false);

            // 使用 SmoothStep (3t^2 - 2t^3) 模拟加减速曲线
            double t = (double)i / steps;
            double ease = t * t * (3.0 - 2.0 * t);

            var next = new Location(
                start.X + dx * ease,
                start.Y + dy * ease,
                start.Z + dz * ease,
                Location.NormalizeAngle(start.Rotation + dc * ease),
                LengthUnit.Millimeters);

            UpdateLocation(next);
        }

        UpdateLocation(target);
    }

    private void UpdateLocation(Location location)
    {
        lock (_stateLock)
        {
            _currentLocation = location;
            _axes[AxisType.X].Coordinate = location.X;
            _axes[AxisType.Y].Coordinate = location.Y;
            _axes[AxisType.Z].Coordinate = location.Z;
            _axes[AxisType.Rotation].Coordinate = location.Rotation;
        }

        LocationChanged?.Invoke(location);
    }

    private void EnsureEnabled()
    {
        if (!IsEnabled)
        {
            throw new InvalidOperationException("Driver is disabled. Please enable the machine first.");
        }
    }

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _commandChannel.Writer.TryComplete();
        _disposeCts.Cancel();
        lock (_stateLock)
        {
            _activeMotionCts.Cancel();
        }
        try
        {
            await _consumerTask.ConfigureAwait(false);
        }
        catch
        {
            // Ignore shutdown exceptions
        }
        _disposeCts.Dispose();
        _activeMotionCts.Dispose();
    }
}

using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.Motion.Machine;

/// <summary>
/// 参考贴片机实现：协调驱动、机头、相机、单写者运动锁与急停旁路。
/// </summary>
public sealed class ReferenceMachine : IMachine
{
    private readonly MachineConfiguration _configuration;
    private readonly SemaphoreSlim _motionLock = new(1, 1);
    private MachineState _state = MachineState.Disabled;
    private int _disposed;

    public string Name { get; }
    public MachineState State
    {
        get => _state;
        private set
        {
            if (_state != value)
            {
                _state = value;
                StateChanged?.Invoke(value);
            }
        }
    }

    public bool IsEnabled => Driver.IsEnabled;
    public bool IsHomed { get; private set; }
    public Location CurrentLocation => Driver.CurrentLocation;
    public IDriver Driver { get; }
    public IHead DefaultHead { get; }

    public event Action<Location>? LocationChanged;
    public event Action<MachineState>? StateChanged;
    public event Action<string>? LogEmitted;

    public ReferenceMachine(MachineConfiguration configuration, IDriver driver, ICamera topCamera)
    {
        _configuration = configuration;
        Name = configuration.MachineName;
        Driver = driver;
        DefaultHead = new ReferenceHead("H1", "Reference Head 1", driver, topCamera, EmitLog);
        Driver.LocationChanged += loc => LocationChanged?.Invoke(loc);
    }

    public async Task SetEnabledAsync(bool enabled, CancellationToken ct = default)
    {
        await _motionLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            await Driver.SetEnabledAsync(enabled, ct).ConfigureAwait(false);
            if (enabled)
            {
                State = MachineState.Idle;
                EmitLog("Machine ENABLED.");
            }
            else
            {
                IsHomed = false;
                await DefaultHead.DefaultNozzle.SetVacuumAsync(false, ct).ConfigureAwait(false);
                State = MachineState.Disabled;
                EmitLog("Machine DISABLED.");
            }
        }
        finally
        {
            _motionLock.Release();
        }
    }

    public async Task HomeAsync(CancellationToken ct = default)
    {
        EnsureEnabled();
        await _motionLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            State = MachineState.Homing;
            EmitLog("Homing all axes...");
            await DefaultHead.HomeAsync(ct).ConfigureAwait(false);
            IsHomed = true;
            State = MachineState.Idle;
            EmitLog($"Homing completed at {CurrentLocation}.");
        }
        catch (OperationCanceledException)
        {
            EmitLog("Homing cancelled.");
            throw;
        }
        finally
        {
            if (State == MachineState.Homing)
            {
                State = IsEnabled ? MachineState.Idle : MachineState.Disabled;
            }
            _motionLock.Release();
        }
    }

    public async Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default)
    {
        EnsureEnabled();
        await _motionLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            State = MachineState.Moving;
            EmitLog($"MoveTo -> {target} (speed x{speedFactor:F1})");
            await Driver.MoveToAsync(target, speedFactor, ct).ConfigureAwait(false);
            State = MachineState.Idle;
        }
        catch (OperationCanceledException)
        {
            EmitLog("MoveTo cancelled.");
            throw;
        }
        finally
        {
            if (State == MachineState.Moving)
            {
                State = IsEnabled ? MachineState.Idle : MachineState.Disabled;
            }
            _motionLock.Release();
        }
    }

    public async Task MoveCameraToAsync(Location worldTarget, double speedFactor = 1.0, CancellationToken ct = default)
    {
        var cal = _configuration.Calibration ?? new CalibrationConfig();
        var off = cal.TopCameraHeadOffsets;
        var machineTarget = new Location(
            worldTarget.X - off.X,
            worldTarget.Y - off.Y,
            cal.SafeZMm,
            worldTarget.Rotation,
            worldTarget.Unit);

        if (CurrentLocation.Z < cal.SafeZMm - 1e-3)
        {
            await MoveToAsync(CurrentLocation.Derive(z: cal.SafeZMm), speedFactor, ct).ConfigureAwait(false);
        }

        await MoveToAsync(machineTarget, speedFactor, ct).ConfigureAwait(false);
        await Driver.WaitForCompletionAsync(ct).ConfigureAwait(false);
    }

    public async Task MoveNozzleToAsync(
        Location worldTarget,
        double speedFactor = 1.0,
        bool moveToSafeZFirst = false,
        CancellationToken ct = default)
    {
        var cal = _configuration.Calibration ?? new CalibrationConfig();
        var off = cal.NozzleHeadOffsets;
        var (runoutX, runoutY) = cal.NozzleRunout?.GetOffsetAtAngle(worldTarget.Rotation) ?? (0.0, 0.0);

        var machineTarget = new Location(
            worldTarget.X - off.X - runoutX,
            worldTarget.Y - off.Y - runoutY,
            worldTarget.Z - off.Z,
            worldTarget.Rotation,
            worldTarget.Unit);

        if (moveToSafeZFirst)
        {
            if (CurrentLocation.Z < cal.SafeZMm - 1e-3)
            {
                await MoveToAsync(CurrentLocation.Derive(z: cal.SafeZMm), speedFactor, ct).ConfigureAwait(false);
            }
            await MoveToAsync(machineTarget.Derive(z: cal.SafeZMm), speedFactor, ct).ConfigureAwait(false);
        }

        await MoveToAsync(machineTarget, speedFactor, ct).ConfigureAwait(false);
        await Driver.WaitForCompletionAsync(ct).ConfigureAwait(false);
    }

    public Task JogAsync(
        double dx = 0,
        double dy = 0,
        double dz = 0,
        double dc = 0,
        double speedFactor = 1.0,
        CancellationToken ct = default)
    {
        var target = CurrentLocation.Add(dx, dy, dz, dc);
        return MoveToAsync(target, speedFactor, ct);
    }

    public async Task EmergencyStopAsync()
    {
        // 旁路 _motionLock，立即触发硬件/驱动急停
        await Driver.EmergencyStopAsync().ConfigureAwait(false);
        IsHomed = false;
        await DefaultHead.DefaultNozzle.SetVacuumAsync(false).ConfigureAwait(false);
        State = MachineState.EmergencyStopped;
        EmitLog("!!! EMERGENCY STOP TRIGGERED !!! All motions halted & vacuum released.");
    }

    private void EnsureEnabled()
    {
        if (!IsEnabled)
        {
            throw new InvalidOperationException("Machine is not enabled.");
        }
    }

    private void EmitLog(string message) => LogEmitted?.Invoke(message);

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        await DefaultHead.DefaultCamera.DisposeAsync().ConfigureAwait(false);
        await Driver.DisposeAsync().ConfigureAwait(false);
        _motionLock.Dispose();
    }
}

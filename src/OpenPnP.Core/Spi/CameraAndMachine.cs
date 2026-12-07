using System.Threading.Channels;
using OpenPnP.Core.Geometry;

namespace OpenPnP.Core.Spi;

/// <summary>
/// 一帧 BGRA32 图像缓冲，由相机采集协程投递到渲染层或视觉管线。
/// </summary>
public sealed record CameraFrame(
    int Width,
    int Height,
    int Stride,
    byte[] BgraPixels,
    Location CapturedAtLocation,
    DateTimeOffset Timestamp,
    long FrameNumber);

public interface ICamera : IAsyncDisposable
{
    string Id { get; }
    string Name { get; }
    int Width { get; }
    int Height { get; }
    double UnitsPerPixelMm { get; }
    bool IsStreaming { get; }

    /// <summary>
    /// 使用有界 DropOldest 策略的实时帧流通道，避免 UI 或视觉处理积压延迟。
    /// </summary>
    ChannelReader<CameraFrame> Frames { get; }

    Task StartStreamingAsync(CancellationToken ct = default);
    Task StopStreamingAsync();
    Task<CameraFrame> CaptureSingleAsync(CancellationToken ct = default);
}

public enum MachineState
{
    Disabled,
    Idle,
    Homing,
    Moving,
    RunningDemo,
    EmergencyStopped
}

public interface IMachine : IAsyncDisposable
{
    string Name { get; }
    MachineState State { get; }
    bool IsEnabled { get; }
    bool IsHomed { get; }
    Location CurrentLocation { get; }
    IDriver Driver { get; }
    IHead DefaultHead { get; }

    event Action<Location>? LocationChanged;
    event Action<MachineState>? StateChanged;
    event Action<string>? LogEmitted;

    Task SetEnabledAsync(bool enabled, CancellationToken ct = default);
    Task HomeAsync(CancellationToken ct = default);
    Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default);

    /// <summary>
    /// 移动顶视相机对准指定世界坐标（自动减去 TopCameraHeadOffsets，并在水平移动前提升至 SafeZ）。
    /// </summary>
    Task MoveCameraToAsync(Location worldTarget, double speedFactor = 1.0, CancellationToken ct = default);

    /// <summary>
    /// 移动吸嘴对准指定世界坐标（自动减去 NozzleHeadOffsets 与当前角度的 Runout 偏心补偿）。
    /// </summary>
    Task MoveNozzleToAsync(Location worldTarget, double speedFactor = 1.0, bool moveToSafeZFirst = false, CancellationToken ct = default);

    Task JogAsync(double dx = 0, double dy = 0, double dz = 0, double dc = 0, double speedFactor = 1.0, CancellationToken ct = default);
    Task EmergencyStopAsync();
}

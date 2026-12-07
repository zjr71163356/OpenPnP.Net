using OpenPnP.Core.Geometry;

namespace OpenPnP.Core.Spi;

public enum AxisType
{
    X,
    Y,
    Z,
    Rotation
}

public interface IAxis
{
    string Id { get; }
    AxisType Type { get; }
    double Coordinate { get; }
    double SoftLimitLow { get; }
    double SoftLimitHigh { get; }
    double HomeCoordinate { get; }
    bool IsInRange(double value);
    void ValidateCoordinate(double value);
}

public interface IDriver : IAsyncDisposable
{
    string Name { get; }
    bool IsEnabled { get; }
    Location CurrentLocation { get; }

    event Action<Location>? LocationChanged;

    Task SetEnabledAsync(bool enabled, CancellationToken ct = default);
    Task HomeAsync(CancellationToken ct = default);
    Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default);

    /// <summary>
    /// 等待下位机规划缓冲区全部物理运动执行完毕（G-code 驱动下发 M400，避免运动中拍糊或空中开气阀）。
    /// </summary>
    Task WaitForCompletionAsync(CancellationToken ct = default);

    /// <summary>
    /// 急停高优先级旁路：立即取消排队与执行中的运动并断能。
    /// </summary>
    Task EmergencyStopAsync();
}

public interface INozzle
{
    string Id { get; }
    string Name { get; }
    bool IsVacuumOn { get; }
    Location Location { get; }

    Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default);
    Task PickAsync(CancellationToken ct = default);
    Task PlaceAsync(CancellationToken ct = default);
    Task SetVacuumAsync(bool on, CancellationToken ct = default);
}

public interface IHead
{
    string Id { get; }
    string Name { get; }
    IReadOnlyList<INozzle> Nozzles { get; }
    INozzle DefaultNozzle { get; }
    ICamera DefaultCamera { get; }
    Task HomeAsync(CancellationToken ct = default);
}

public interface IFeeder
{
    string Id { get; }
    string Name { get; }
    string PartId { get; }
    Location PickLocation { get; }
    Task FeedAsync(INozzle nozzle, CancellationToken ct = default);
}

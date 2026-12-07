using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.JobEngine.Feeders;

public sealed class FeederEmptyException(string feederId, string partId)
    : InvalidOperationException($"Feeder '{feederId}' for part '{partId}' is out of parts.");

public interface IManagedFeeder : IFeeder
{
    FeederKind Kind { get; }
    bool IsEnabled { get; set; }
    int FeedCount { get; }
    int Capacity { get; }
    int RemainingCount => Math.Max(0, Capacity - FeedCount);
    void Reset();
}

/// <summary>
/// 料带供料器（StripFeeder）：每次进料沿料带方向步进 PartPitchMm 计算下一个取料孔位。
/// </summary>
public sealed class StripFeeder : IManagedFeeder
{
    private readonly FeederConfig _config;

    public string Id => _config.Id;
    public string Name => _config.Name;
    public FeederKind Kind => FeederKind.Strip;
    public string PartId => _config.PartId;
    public bool IsEnabled { get => _config.Enabled; set => _config.Enabled = value; }
    public int FeedCount => _config.FeedCount;
    public int Capacity => _config.MaxFeedCount;

    public Location PickLocation =>
        _config.PickLocation.Add(dy: Math.Max(0, _config.FeedCount - 1) * _config.PartPitchMm);

    public StripFeeder(FeederConfig config) => _config = config;

    public Task FeedAsync(INozzle nozzle, CancellationToken ct = default)
    {
        ct.ThrowIfCancellationRequested();
        if (_config.FeedCount >= _config.MaxFeedCount)
        {
            throw new FeederEmptyException(Id, PartId);
        }

        _config.FeedCount++;
        return Task.CompletedTask;
    }

    public void Reset() => _config.FeedCount = 0;
}

/// <summary>
/// 电动自动供料器（AutoFeeder）：固定取料点，进料时驱动电推杆/马达推进一格。
/// </summary>
public sealed class AutoFeeder : IManagedFeeder
{
    private readonly FeederConfig _config;

    public string Id => _config.Id;
    public string Name => _config.Name;
    public FeederKind Kind => FeederKind.Auto;
    public string PartId => _config.PartId;
    public bool IsEnabled { get => _config.Enabled; set => _config.Enabled = value; }
    public int FeedCount => _config.FeedCount;
    public int Capacity => _config.MaxFeedCount;
    public Location PickLocation => _config.PickLocation;

    public AutoFeeder(FeederConfig config) => _config = config;

    public async Task FeedAsync(INozzle nozzle, CancellationToken ct = default)
    {
        if (_config.FeedCount >= _config.MaxFeedCount)
        {
            throw new FeederEmptyException(Id, PartId);
        }

        // 模拟电动供料器进料脉冲耗时
        await Task.Delay(35, ct).ConfigureAwait(false);
        _config.FeedCount++;
    }

    public void Reset() => _config.FeedCount = 0;
}

/// <summary>
/// 矩阵料盘供料器（TrayFeeder）：按 Rows × Columns 行列间距自动推算每颗 IC 的取料坐标。
/// </summary>
public sealed class TrayFeeder : IManagedFeeder
{
    private readonly FeederConfig _config;

    public string Id => _config.Id;
    public string Name => _config.Name;
    public FeederKind Kind => FeederKind.Tray;
    public string PartId => _config.PartId;
    public bool IsEnabled { get => _config.Enabled; set => _config.Enabled = value; }
    public int FeedCount => _config.FeedCount;
    public int Capacity => Math.Max(1, _config.TrayRows * _config.TrayColumns);

    public Location PickLocation
    {
        get
        {
            int idx = Math.Max(0, _config.FeedCount - 1);
            int cols = Math.Max(1, _config.TrayColumns);
            int row = idx / cols;
            int col = idx % cols;
            return _config.PickLocation.Add(
                dx: col * _config.TrayPitchXMm,
                dy: row * _config.TrayPitchYMm);
        }
    }

    public TrayFeeder(FeederConfig config) => _config = config;

    public Task FeedAsync(INozzle nozzle, CancellationToken ct = default)
    {
        ct.ThrowIfCancellationRequested();
        if (_config.FeedCount >= Capacity)
        {
            throw new FeederEmptyException(Id, PartId);
        }

        _config.FeedCount++;
        return Task.CompletedTask;
    }

    public void Reset() => _config.FeedCount = 0;
}

public sealed class FeederRegistry
{
    private readonly List<IManagedFeeder> _feeders = [];

    public IReadOnlyList<IManagedFeeder> Feeders => _feeders;

    public FeederRegistry(IEnumerable<FeederConfig> configs)
    {
        foreach (var cfg in configs)
        {
            _feeders.Add(CreateFeeder(cfg));
        }
    }

    public static IManagedFeeder CreateFeeder(FeederConfig cfg) => cfg.Kind switch
    {
        FeederKind.Strip => new StripFeeder(cfg),
        FeederKind.Auto => new AutoFeeder(cfg),
        FeederKind.Tray => new TrayFeeder(cfg),
        _ => new AutoFeeder(cfg)
    };

    public IManagedFeeder? FindFeederForPart(string partId, bool includeEmpty = false) =>
        _feeders.FirstOrDefault(f =>
            f.IsEnabled &&
            f.RemainingCount > 0 &&
            f.PartId.Equals(partId, StringComparison.OrdinalIgnoreCase))
        ?? (includeEmpty
            ? _feeders.FirstOrDefault(f =>
                f.IsEnabled &&
                f.PartId.Equals(partId, StringComparison.OrdinalIgnoreCase))
            : null);

    public void ResetAll()
    {
        foreach (var feeder in _feeders)
        {
            feeder.Reset();
        }
    }

    public void SyncWith(IEnumerable<FeederConfig> configs)
    {
        var existing = _feeders.Select(f => f.Id).ToHashSet(StringComparer.OrdinalIgnoreCase);
        foreach (var cfg in configs)
        {
            if (existing.Add(cfg.Id))
            {
                _feeders.Add(CreateFeeder(cfg));
            }
        }
    }
}

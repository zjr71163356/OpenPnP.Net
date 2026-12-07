using OpenPnP.Core.Geometry;
using OpenPnP.Core.Spi;

namespace OpenPnP.Motion.Machine;

public sealed class ReferenceNozzle : INozzle
{
    private readonly IDriver _driver;
    private readonly Action<string> _log;

    public string Id { get; }
    public string Name { get; }
    public bool IsVacuumOn { get; private set; }
    public Location Location => _driver.CurrentLocation;

    public ReferenceNozzle(string id, string name, IDriver driver, Action<string> log)
    {
        Id = id;
        Name = name;
        _driver = driver;
        _log = log;
    }

    public Task MoveToAsync(Location target, double speedFactor = 1.0, CancellationToken ct = default) =>
        _driver.MoveToAsync(target, speedFactor, ct);

    public async Task PickAsync(CancellationToken ct = default)
    {
        await SetVacuumAsync(true, ct).ConfigureAwait(false);
        await Task.Delay(80, ct).ConfigureAwait(false);
        _log($"Nozzle [{Name}] picked component at {Location}.");
    }

    public async Task PlaceAsync(CancellationToken ct = default)
    {
        await SetVacuumAsync(false, ct).ConfigureAwait(false);
        await Task.Delay(80, ct).ConfigureAwait(false);
        _log($"Nozzle [{Name}] placed component at {Location}.");
    }

    public Task SetVacuumAsync(bool on, CancellationToken ct = default)
    {
        IsVacuumOn = on;
        _log($"Nozzle [{Name}] vacuum -> {(on ? "ON" : "OFF")}.");
        return Task.CompletedTask;
    }
}

public sealed class ReferenceHead : IHead
{
    private readonly IDriver _driver;

    public string Id { get; }
    public string Name { get; }
    public IReadOnlyList<INozzle> Nozzles { get; }
    public INozzle DefaultNozzle => Nozzles[0];
    public ICamera DefaultCamera { get; }

    public ReferenceHead(string id, string name, IDriver driver, ICamera defaultCamera, Action<string> log)
    {
        Id = id;
        Name = name;
        _driver = driver;
        DefaultCamera = defaultCamera;
        Nozzles = [new ReferenceNozzle("N1", "Nozzle 1 (0603/QFP)", driver, log)];
    }

    public Task HomeAsync(CancellationToken ct = default) => _driver.HomeAsync(ct);
}

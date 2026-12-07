using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Persistence;
using OpenPnP.Vision.Cameras;
using Xunit;

namespace OpenPnP.Core.Tests;

public class SimulationMachineTests
{
    [Fact]
    public async Task Machine_EnableHomeAndMoveTo_UpdatesCoordinates()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);

        await machine.SetEnabledAsync(true);
        await machine.HomeAsync();
        Assert.True(machine.IsHomed);

        var target = new Location(100, 75, -10, 45);
        await machine.MoveToAsync(target, speedFactor: 3.0);

        Assert.Equal(100, machine.CurrentLocation.X, precision: 2);
        Assert.Equal(75, machine.CurrentLocation.Y, precision: 2);
        Assert.Equal(-10, machine.CurrentLocation.Z, precision: 2);
        Assert.Equal(45, machine.CurrentLocation.Rotation, precision: 2);
    }

    [Fact]
    public async Task Machine_MoveOutsideSoftLimits_ThrowsArgumentOutOfRangeException()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);

        await machine.SetEnabledAsync(true);

        await Assert.ThrowsAsync<ArgumentOutOfRangeException>(() =>
            machine.MoveToAsync(new Location(999, 50, 0, 0)));
    }

    [Fact]
    public async Task Machine_EmergencyStop_CancelsInFlightMotionImmediately()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);

        await machine.SetEnabledAsync(true);
        var moveTask = machine.MoveToAsync(new Location(280, 200, 0, 0), speedFactor: 0.3);

        await Task.Delay(50);
        await machine.EmergencyStopAsync();

        await Assert.ThrowsAnyAsync<OperationCanceledException>(() => moveTask);
        Assert.Equal(MachineState.EmergencyStopped, machine.State);
        Assert.False(machine.IsEnabled);
        Assert.True(machine.CurrentLocation.X < 280);
    }

    [Fact]
    public async Task SimulatedTopCamera_StreamsFramesThroughBoundedChannel()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var camera = new SimulatedTopCamera(
            config.TopCamera,
            config.DemoBoard,
            () => new Location(100, 75, 0, 0));

        await camera.StartStreamingAsync();
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(2));
        var frame = await camera.Frames.ReadAsync(cts.Token);

        Assert.Equal(config.TopCamera.Width, frame.Width);
        Assert.Equal(config.TopCamera.Height, frame.Height);
        Assert.Equal(frame.Width * frame.Height * 4, frame.BgraPixels.Length);
        await camera.StopStreamingAsync();
    }

    [Fact]
    public async Task JsonConfigurationStore_RoundTripsConfiguration()
    {
        var tempDir = Path.Combine(Path.GetTempPath(), "openpnp-net-test-" + Guid.NewGuid().ToString("N"));
        try
        {
            var store = new JsonConfigurationStore(tempDir);
            var created = await store.LoadOrCreateDefaultAsync();
            created.MachineName = "Custom PnP Prototype";
            await store.SaveAsync(created);

            var reloaded = await store.LoadOrCreateDefaultAsync();
            Assert.Equal("Custom PnP Prototype", reloaded.MachineName);
            Assert.Equal(created.DemoBoard.Placements.Count, reloaded.DemoBoard.Placements.Count);
        }
        finally
        {
            if (Directory.Exists(tempDir))
            {
                Directory.Delete(tempDir, recursive: true);
            }
        }
    }
}

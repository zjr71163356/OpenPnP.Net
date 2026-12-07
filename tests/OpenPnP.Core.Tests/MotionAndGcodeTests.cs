using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Motion.Axes;
using OpenPnP.Motion.Drivers;
using Xunit;

namespace OpenPnP.Core.Tests;

public class MotionAndGcodeTests
{
    [Fact]
    public void AxisTransformPipeline_RoundTripsSkewAndScaleAccurately()
    {
        var transform = new LinearOrthogonalityTransform
        {
            ScaleX = 1.005,
            ScaleY = 0.998,
            SkewXY = 0.012,
            OffsetX = 1.5,
            OffsetY = -0.75
        };

        var pipeline = new AxisTransformPipeline().Add(transform);
        var logical = new Location(120.5, 84.25, -10, 45);
        var raw = pipeline.ToRaw(logical);
        var restored = pipeline.ToLogical(raw);

        Assert.NotEqual(logical.X, raw.X);
        Assert.Equal(logical.X, restored.X, precision: 6);
        Assert.Equal(logical.Y, restored.Y, precision: 6);
    }

    [Fact]
    public void BacklashCompensator_GeneratesOvershootWhenApproachingInBacklashDirection()
    {
        var comp = new BacklashCompensator { BacklashXMm = 0.5, BacklashYMm = 0 };
        var start = new Location(10, 10);
        var forwardTarget = new Location(50, 10);
        var backwardTarget = new Location(5, 10);

        var forwardWaypoints = comp.PlanWaypoints(start, forwardTarget);
        var backwardWaypoints = comp.PlanWaypoints(start, backwardTarget);

        Assert.Equal(2, forwardWaypoints.Count);
        Assert.Equal(50.5, forwardWaypoints[0].X, precision: 6);
        Assert.Equal(50.0, forwardWaypoints[1].X, precision: 6);

        Assert.Single(backwardWaypoints);
        Assert.Equal(5.0, backwardWaypoints[0].X, precision: 6);
    }

    [Fact]
    public async Task GcodeAsyncDriver_OverLoopbackTransport_SendsExpectedProtocolCommandsAndEStop()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var transport = new LoopbackGcodeTransport(simulatedLatencyMs: 1);
        await using var driver = new GcodeAsyncDriver(config, transport);

        await driver.SetEnabledAsync(true);
        await driver.HomeAsync();
        await driver.MoveToAsync(new Location(100, 50, -5, 90), speedFactor: 1.0);
        await driver.EmergencyStopAsync();

        var sent = transport.SentHistory;
        Assert.Contains("M17", sent);
        Assert.Contains("G28", sent);
        Assert.Contains(sent, line => line.StartsWith("G0 X100.000 Y50.000 Z-5.000 C90.000"));
        Assert.Contains("M112", sent);
        Assert.False(driver.IsEnabled);
    }
}

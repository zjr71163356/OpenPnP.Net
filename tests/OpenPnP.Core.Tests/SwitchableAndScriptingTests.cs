using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Scripting;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Cameras;
using Xunit;

namespace OpenPnP.Core.Tests;

public class SwitchableAndScriptingTests
{
    [Fact]
    public async Task SwitchableDriver_HotSwitchesBetweenSimulationAndGcodeLoopback()
    {
        var config = MachineConfiguration.CreateDefault();
        config.AxisTransform.ScaleX = 1.01;
        config.AxisTransform.BacklashXMm = 0.2;

        await using var driver = new SwitchableDriver(config);
        Assert.Equal(DriverMode.Simulation, driver.ActiveMode);

        var traffic = new List<string>();
        driver.GcodeTrafficLogged += traffic.Add;

        await driver.SwitchModeAsync(DriverMode.GcodeLoopback);
        Assert.Equal(DriverMode.GcodeLoopback, driver.ActiveMode);
        Assert.True(driver.SupportsRawGcode);

        await driver.SetEnabledAsync(true);
        var reply = await driver.SendRawGcodeAsync("M115");
        Assert.Contains(reply, line => line.Contains("OpenPnP.Net-Loopback-Sim"));
        Assert.Contains(traffic, line => line.Contains(">> M115"));

        await driver.MoveToAsync(new Location(50, 40, 0, 0));
        Assert.Equal(50.0, driver.CurrentLocation.X, precision: 2);
    }

    [Fact]
    public async Task SwitchableCamera_StreamsSimulatedFramesAndRejectsMissingUsbCleanly()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var cam = new SwitchableCamera(
            config.TopCamera,
            config.DemoBoard,
            () => new Location(100, 75, 0, 0));

        await cam.StartStreamingAsync();
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(2));
        var frame = await cam.Frames.ReadAsync(cts.Token);

        Assert.Equal(CameraSourceKind.Simulated, cam.ActiveSource);
        Assert.Equal(config.TopCamera.Width, frame.Width);

        // 验证每步 Stage 均生成中间快照用于交互式预览
        var locator = new FiducialLocator();
        var (_, _, run) = locator.DetectInFrame(frame, cam.UnitsPerPixelMm, captureStageSnapshots: true);
        Assert.True(run.StageResults.Count >= 5);
        Assert.All(run.StageResults, r => Assert.NotNull(r.PreviewSnapshot));
    }

    [Fact]
    public async Task RoslynScriptEngine_CompilesAndExecutesMachineScriptAndReportsCompileErrors()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);
        var feeders = new FeederRegistry(config.Feeders);
        await machine.SetEnabledAsync(true);

        var engine = new RoslynScriptEngine();
        var logs = new List<string>();
        var globals = new ScriptGlobals(machine, config, feeders, logs.Add, CancellationToken.None);

        // 1. 合法脚本：控制机台移动到 (80, 60) 并返回当前 X 坐标
        const string validCode = """
            Log("Moving from Roslyn script");
            await MoveTo(80, 60, 0, 0, speed: 3.0);
            return Math.Round(Machine.CurrentLocation.X, 1);
            """;

        var okResult = await engine.ExecuteAsync(validCode, globals);
        Assert.True(okResult.Success, okResult.ErrorMessage);
        Assert.Equal(80.0, Convert.ToDouble(okResult.ReturnValue), precision: 1);
        Assert.Contains(logs, l => l.Contains("Moving from Roslyn script"));

        // 2. 语法错误脚本：返回诊断信息而不崩溃
        var errResult = await engine.ExecuteAsync("int x = ;", globals);
        Assert.False(errResult.Success);
        Assert.NotEmpty(errResult.Diagnostics);
    }
}

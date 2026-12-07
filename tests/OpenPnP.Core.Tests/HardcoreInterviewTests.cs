using System.Diagnostics;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Motion.Axes;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Planning;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Cameras;
using OpenPnP.Vision.Pipeline;
using Xunit;
using Xunit.Abstractions;

namespace OpenPnP.Core.Tests;

public class HardcoreInterviewTests(ITestOutputHelper output)
{
    [Fact]
    public async Task GcodeAsyncDriver_M114SyncAndAutoReconnect_RecoversAfterSimulatedDisconnect()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var transport = new LoopbackGcodeTransport(simulatedLatencyMs: 2);
        await using var driver = new GcodeAsyncDriver(config, transport)
        {
            AutoReconnect = true,
            MaxReconnectAttempts = 3,
            ReconnectDelayMs = 20
        };
        driver.TransformPipeline.Add(new LinearOrthogonalityTransform { ScaleX = 1.0, ScaleY = 1.0, OffsetX = 2.0, OffsetY = -1.0 });

        var connStates = new List<bool>();
        int reconnectCount = 0;
        driver.ConnectionStateChanged += s => connStates.Add(s);
        driver.ReconnectAttempted += _ => Interlocked.Increment(ref reconnectCount);

        await driver.SetEnabledAsync(true);
        Assert.True(driver.IsConnected);

        // 1. 模拟下位机物理坐标为 raw(52, 29, -5, 45)，经逆变换 Offset(+2, -1) 后逻辑坐标应精确同步为 (50, 30, -5, 45)
        transport.SetSimulatedControllerPosition(52.0, 29.0, -5.0, 45.0);
        var synced = await driver.SyncPositionAsync();
        Assert.Equal(50.0, synced.X, precision: 3);
        Assert.Equal(30.0, synced.Y, precision: 3);
        Assert.Equal(-5.0, synced.Z, precision: 3);
        Assert.Equal(45.0, synced.Rotation, precision: 3);

        // 2. 模拟链路突然断开 -> 驱动自动重连并恢复指令通信
        transport.SimulateDisconnect();
        await Task.Delay(120);

        Assert.True(transport.ConnectCount >= 2, $"Expected auto-reconnect, ConnectCount={transport.ConnectCount}");
        Assert.True(reconnectCount >= 1);
        Assert.True(driver.IsConnected);

        // 重连后可继续正常移动并同步坐标
        await driver.MoveToAsync(new Location(80, 60, -2, 90));
        var afterReconnectSync = await driver.SyncPositionAsync();
        Assert.Equal(80.0, afterReconnectSync.X, precision: 2);
        Assert.Equal(60.0, afterReconnectSync.Y, precision: 2);
        output.WriteLine($"[Gcode Reconnect] ConnectCount={transport.ConnectCount}, ReconnectAttempts={reconnectCount}, Synced={afterReconnectSync}");
    }

    [Theory]
    [InlineData(200.0, 200.0, 1500.0, 15000.0)]  // 完整 7 段（达 Amax 与 Vmax + 匀速段）
    [InlineData(25.0, 200.0, 1500.0, 15000.0)]   // 6 段（达 Amax，无匀速段）
    [InlineData(50.0, 40.0, 1500.0, 15000.0)]    // 5 段（达 Vmax，未达 Amax）
    [InlineData(0.5, 200.0, 1500.0, 15000.0)]    // 4 段极短行程（均未达 Amax/Vmax）
    [InlineData(-80.0, 180.0, 1200.0, 10000.0)]  // 负方向完整运动
    public void SCurveTrajectoryPlanner_SatisfiesExactBoundaryAndKinematicLimits(
        double distanceMm, double vMax, double aMax, double jMax)
    {
        var profile = SCurveTrajectoryPlanner.Plan(distanceMm, vMax, aMax, jMax);
        Assert.True(profile.TotalDurationSec > 0);

        var start = profile.SampleAt(0);
        var end = profile.SampleAt(profile.TotalDurationSec);
        Assert.Equal(0.0, start.PositionMm, precision: 6);
        Assert.Equal(distanceMm, end.PositionMm, precision: 4);
        Assert.Equal(0.0, end.VelocityMmPerSec, precision: 4);
        Assert.Equal(0.0, end.AccelerationMmPerSec2, precision: 4);

        var samples = profile.SampleSeries(profile.TotalDurationSec / 400.0);
        double sign = Math.Sign(distanceMm);
        double prevPos = 0;

        foreach (var s in samples)
        {
            Assert.True(Math.Abs(s.VelocityMmPerSec) <= vMax + 1e-3, $"Velocity exceeded: {s.VelocityMmPerSec}");
            Assert.True(Math.Abs(s.AccelerationMmPerSec2) <= aMax + 1e-2, $"Accel exceeded: {s.AccelerationMmPerSec2}");
            Assert.True(Math.Abs(s.JerkMmPerSec3) <= jMax + 1e-2, $"Jerk exceeded: {s.JerkMmPerSec3}");
            Assert.True(sign * (s.PositionMm - prevPos) >= -1e-6, "Position must be monotonic.");
            prevPos = s.PositionMm;
        }

        output.WriteLine($"[S-Curve D={distanceMm}mm] T={profile.TotalDurationSec * 1000:F2}ms, Vpeak={profile.PeakVelocityMmPerSec:F1}mm/s, Apeak={profile.PeakAccelerationMmPerSec2:F1}mm/s²");
    }

    [Fact]
    public void TrapezoidalTrajectoryPlanner_HandlesLongAndShortTriangularMoves()
    {
        var longMove = TrapezoidalTrajectoryPlanner.Plan(120.0, 150.0, 1000.0);
        var shortMove = TrapezoidalTrajectoryPlanner.Plan(5.0, 150.0, 1000.0);

        Assert.Equal(120.0, longMove.SampleAt(longMove.TotalDurationSec).PositionMm, precision: 3);
        Assert.Equal(5.0, shortMove.SampleAt(shortMove.TotalDurationSec).PositionMm, precision: 3);
        Assert.True(shortMove.PeakVelocityMmPerSec < 150.0);
    }

    [Fact]
    public async Task AdvancedOpenCvStages_RoiTemplateMatchAndUndistort_WorkEndToEnd()
    {
        var config = MachineConfiguration.CreateDefault();
        var fid1 = config.DemoBoard.Placements.First(p => p.Id == "FID1");
        await using var cam = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => fid1.Location);
        var frame = await cam.CaptureSingleAsync();

        // 1. 从画面中心裁取 60x60 模板，再用 RoiCrop + TemplateMatch 还原全图精确中心坐标
        using var fullBgra = new Mat(frame.Height, frame.Width, MatType.CV_8UC4);
        System.Runtime.InteropServices.Marshal.Copy(frame.BgraPixels, 0, fullBgra.Data, frame.BgraPixels.Length);
        using var fullBgr = new Mat();
        Cv2.CvtColor(fullBgra, fullBgr, ColorConversionCodes.BGRA2BGR);
        using var template = new Mat(fullBgr, new Rect(frame.Width / 2 - 30, frame.Height / 2 - 30, 60, 60)).Clone();

        var pipeline = new VisionPipeline("Undistort + ROI + TemplateMatch")
            .AddStage(new UndistortStage { K1 = -0.02, K2 = 0.005 })
            .AddStage(new RoiCropStage { CenterCrop = true, Width = 240, Height = 240 })
            .AddStage(new TemplateMatchStage(template) { MinScore = 0.85 })
            .AddStage(new DrawDebugOverlayStage());

        var run = pipeline.Execute(frame, captureStageSnapshots: true);
        var match = Assert.IsType<DetectedTemplateMatch>(run.FinalModel);

        Assert.True(match.Score >= 0.90, $"Expected template score >= 0.90, actual={match.Score:F3}");
        Assert.InRange(Math.Abs(match.CenterX - frame.Width * 0.5), 0, 2.5);
        Assert.InRange(Math.Abs(match.CenterY - frame.Height * 0.5), 0, 2.5);
        output.WriteLine($"[TemplateMatch] Center=({match.CenterX:F1}, {match.CenterY:F1}), Score={match.Score:F4}");
    }

    [Fact]
    public async Task OpenCvVisionPipeline_1000Iterations_BenchmarkAndUnmanagedMemoryRegression()
    {
        var config = MachineConfiguration.CreateDefault();
        var fid1 = config.DemoBoard.Placements.First(p => p.Id == "FID1");
        await using var cam = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => fid1.Location);
        var frame = await cam.CaptureSingleAsync();
        var locator = new FiducialLocator();

        // 预热 20 次以稳定 OpenCV 内部线程池与缓存分配
        for (int i = 0; i < 20; i++)
        {
            var (c, _, _) = locator.DetectInFrame(frame, cam.UnitsPerPixelMm);
            Assert.NotNull(c);
        }

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();

        using var proc = Process.GetCurrentProcess();
        proc.Refresh();
        long memBeforeBytes = proc.PrivateMemorySize64;

        const int iterations = 1000;
        var sw = Stopwatch.StartNew();
        for (int i = 0; i < iterations; i++)
        {
            var (circle, _, _) = locator.DetectInFrame(frame, cam.UnitsPerPixelMm);
            Assert.NotNull(circle);
        }
        sw.Stop();

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();

        proc.Refresh();
        long memAfterBytes = proc.PrivateMemorySize64;
        double deltaMb = (memAfterBytes - memBeforeBytes) / (1024.0 * 1024.0);
        double avgMs = sw.Elapsed.TotalMilliseconds / iterations;
        double fps = 1000.0 / avgMs;

        output.WriteLine(
            $"[1000x OpenCV Benchmark] Total={sw.Elapsed.TotalMilliseconds:F1}ms | Avg={avgMs:F3}ms/frame ({fps:F1} FPS) | PrivateMemDelta={deltaMb:+0.00;-0.00} MB");

        // 无 ResourcesTracker 时 1000 次 640x480 6-Stage 管线会泄漏 > 5000 MB；验证确定性释放后内存增长 < 32 MB
        Assert.True(deltaMb < 32.0, $"Potential unmanaged OpenCV memory leak: PrivateMemory grew by {deltaMb:F2} MB over {iterations} runs.");
    }
}

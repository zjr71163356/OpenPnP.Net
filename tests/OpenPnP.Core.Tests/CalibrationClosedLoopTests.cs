using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Calibration;
using OpenPnP.Vision.Cameras;
using Xunit;
using Xunit.Abstractions;

namespace OpenPnP.Core.Tests;

public class CalibrationClosedLoopTests(ITestOutputHelper output)
{
    [Fact]
    public async Task HeadOffsetsAndNozzleRunout_CompensateMachineMoveCoordinatesExactly()
    {
        var config = MachineConfiguration.CreateDefault();
        config.Calibration.NozzleHeadOffsets = new Location(-25.0, 10.0, 0, 0);
        config.Calibration.NozzleRunout = new NozzleRunoutConfig
        {
            IsCalibrated = true,
            CenterOffsetXMm = 0.10,
            CenterOffsetYMm = -0.20,
            RadiusMm = 0.30,
            PhaseOffsetDeg = 0.0
        };

        await using var driver = new SimulationDriver(config);
        await using var cam = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, cam);
        await machine.SetEnabledAsync(true);

        // C=90° 时 runout = (0.10 + 0, -0.20 + 0.30) = (0.10, +0.10)
        // machineTarget = world(100, 80) - headOffset(-25, 10) - runout(0.10, 0.10) = (124.90, 69.90)
        await machine.MoveNozzleToAsync(new Location(100.0, 80.0, -10.0, 90.0), speedFactor: 4.0, moveToSafeZFirst: true);

        Assert.Equal(124.90, machine.CurrentLocation.X, precision: 2);
        Assert.Equal(69.90, machine.CurrentLocation.Y, precision: 2);
        Assert.Equal(-10.0, machine.CurrentLocation.Z, precision: 2);
        Assert.Equal(90.0, machine.CurrentLocation.Rotation, precision: 2);

        // 验证两步压印偏心公式：吸嘴压印在 (125, 70)，顶视相机对准压印中心在 (100, 80) -> NozzleHeadOffset = (-25, +10)
        var solved = PhysicalCalibrationService.ComputeAndApplyNozzleHeadOffset(
            config,
            nozzleStampMachineLoc: new Location(125, 70),
            cameraCenteredMachineLoc: new Location(100, 80));
        Assert.Equal(-25.0, solved.X, precision: 4);
        Assert.Equal(10.0, solved.Y, precision: 4);
    }

    [Fact]
    public async Task CalibrateUnitsPerPixel_OnRealOpenPnPTestImage_RecoversExactPixelScale()
    {
        string imagePath = Path.GetFullPath(
            Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "OpenPnP.Wpf", "Assets", "pnp-test.png"));
        Assert.True(File.Exists(imagePath));

        var config = MachineConfiguration.CreateDefault();
        config.Calibration.CameraSettlingTimeMs = 0;
        var fid1 = config.DemoBoard.Placements.First(p => p.Id == "FID1");

        await using var driver = new SimulationDriver(config);
        await using var imageCamera = new ImageCamera(config.TopCamera, imagePath, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, imageCamera);
        await machine.SetEnabledAsync(true);

        var service = new PhysicalCalibrationService();
        var result = await service.CalibrateUnitsPerPixelAsync(
            machine, config, fid1.Location, stepXMm: 2.0, stepYMm: 0.0, speedFactor: 4.0);

        output.WriteLine(result.Summary);
        // 真实 pnp-test.png 的标称像素当量为 0.04233 mm/px，验证误差 < 2%
        double relError = Math.Abs(result.MeasuredUnitsPerPixelMm - 0.04233) / 0.04233;
        Assert.True(relError < 0.02, $"Expected < 2% relative error, got {relError:P2} ({result.MeasuredUnitsPerPixelMm:F5})");
    }

    [Fact]
    public async Task CalibrateNozzleRunout_12AnglesCircleFit_RecoversExactEccentricity()
    {
        var config = MachineConfiguration.CreateDefault();
        config.Calibration.CameraSettlingTimeMs = 0;

        await using var driver = new SimulationDriver(config);
        await using var cam = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, cam);
        await machine.SetEnabledAsync(true);

        var service = new PhysicalCalibrationService();
        var result = await service.CalibrateNozzleRunoutAsync(
            machine,
            config,
            sampleCount: 12,
            speedFactor: 5.0,
            simulatedEccentricity: (CenterX: 0.18, CenterY: -0.12, Radius: 0.32, PhaseDeg: 35.0));

        output.WriteLine(result.Summary);
        Assert.True(result.Runout.IsCalibrated);
        Assert.Equal(12, result.Samples.Count);
        Assert.InRange(Math.Abs(result.Runout.CenterOffsetXMm - 0.18), 0, 0.02);
        Assert.InRange(Math.Abs(result.Runout.CenterOffsetYMm - (-0.12)), 0, 0.02);
        Assert.InRange(Math.Abs(result.Runout.RadiusMm - 0.32), 0, 0.02);
        Assert.InRange(Math.Abs(result.Runout.PhaseOffsetDeg - 35.0), 0, 2.5);
        Assert.True(result.Runout.MaxResidualMm < 0.02);
    }

    [Fact]
    public void CalibrateLensDistortion_MultiViewChessboards_SolvesCameraIntrinsicsAndDistortion()
    {
        var config = MachineConfiguration.CreateDefault();
        var patternSize = new Size(7, 5);
        var views = PhysicalCalibrationService.GenerateSyntheticChessboardViews(patternSize, viewCount: 6);

        try
        {
            var result = PhysicalCalibrationService.CalibrateLensDistortion(views, patternSize, squareSizeMm: 2.0f, config);
            output.WriteLine(result.Summary);

            Assert.Equal(6, result.UsedViewCount);
            Assert.True(config.Calibration.LensCalibrationEnabled);
            Assert.True(result.Fx > 100 && result.Fy > 100);
            Assert.True(result.RmsReprojectionErrorPx < 1.5, $"RMS error too high: {result.RmsReprojectionErrorPx}");
        }
        finally
        {
            foreach (var v in views) v.Dispose();
        }
    }

    [Fact]
    public void BottomVision_RotationCoupledCompensation_RotatesOffsetVectorWithNozzleAngle()
    {
        var dummyFrame = new Core.Spi.CameraFrame(10, 10, 40, new byte[400], Location.Zero, DateTimeOffset.Now, 0);
        var vision = new BottomVisionResult(true, OffsetXMm: 1.0, OffsetYMm: 0.0, AngleErrorDeg: 0.0, dummyFrame, "ok");

        // 1. 目标贴装角 0°：直接减去 (1, 0) -> (99, 50)
        var comp0 = BottomVisionAligner.ComputeCompensatedPlacementLocation(new Location(100, 50, -10, 0), vision, captureAngleDeg: 0);
        Assert.Equal(99.0, comp0.X, precision: 4);
        Assert.Equal(50.0, comp0.Y, precision: 4);

        // 2. 目标贴装角 +90°：吸嘴顺旋转 +90° 后原 (+1, 0) 偏心旋转至 (0, +1) -> 需减去 (0, +1) 得 (100, 49)
        var comp90 = BottomVisionAligner.ComputeCompensatedPlacementLocation(new Location(100, 50, -10, 90), vision, captureAngleDeg: 0);
        Assert.Equal(100.0, comp90.X, precision: 4);
        Assert.Equal(49.0, comp90.Y, precision: 4);

        // 3. 目标贴装角 180°：偏心旋转至 (-1, 0) -> 需减去 (-1, 0) 得 (101, 50)
        var comp180 = BottomVisionAligner.ComputeCompensatedPlacementLocation(new Location(100, 50, -10, 180), vision, captureAngleDeg: 0);
        Assert.Equal(101.0, comp180.X, precision: 4);
        Assert.Equal(50.0, comp180.Y, precision: 4);
    }
}

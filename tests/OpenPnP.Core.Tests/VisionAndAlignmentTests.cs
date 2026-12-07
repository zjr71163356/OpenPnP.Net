using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Cameras;
using Xunit;

namespace OpenPnP.Core.Tests;

public class VisionAndAlignmentTests
{
    [Fact]
    public void BoardTransform_SolvesTranslationRotationAndScaleFromTwoFiducials()
    {
        var nom1 = new Location(10, 10);
        var nom2 = new Location(110, 10);

        var trueTransform = new BoardTransform(OffsetX: 2.5, OffsetY: -1.25, RotationDeg: 5.0, Scale: 1.01);
        var meas1 = trueTransform.Apply(nom1);
        var meas2 = trueTransform.Apply(nom2);

        var solved = BoardTransform.SolveFromTwoPoints(nom1, meas1, nom2, meas2);

        Assert.Equal(2.5, solved.OffsetX, precision: 4);
        Assert.Equal(-1.25, solved.OffsetY, precision: 4);
        Assert.Equal(5.0, solved.RotationDeg, precision: 4);
        Assert.Equal(1.01, solved.Scale, precision: 4);
    }

    [Fact]
    public async Task FiducialLocator_DetectsSimulatedGoldenMarkWithinSubMillimeterAccuracy()
    {
        var config = MachineConfiguration.CreateDefault();
        var fid1 = config.DemoBoard.Placements.First(p => p.Type == PlacementType.Fiducial);

        // 模拟相机停在 Mark 点附近轻微偏移 (+0.6mm, -0.4mm)
        var cameraPos = fid1.Location.Add(dx: 0.6, dy: -0.4);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => cameraPos);

        var frame = await camera.CaptureSingleAsync();
        var locator = new FiducialLocator();
        var (circle, measured, _) = locator.DetectInFrame(frame, camera.UnitsPerPixelMm);

        Assert.NotNull(circle);
        Assert.True(fid1.Location.Distance2D(measured) < 0.2,
            $"Expected fiducial error < 0.2mm, actual={fid1.Location.Distance2D(measured):F3}mm");
    }

    [Fact]
    public void BottomVisionAligner_MeasuresInjectedComponentOffsetAndAngleAccurately()
    {
        var aligner = new BottomVisionAligner();
        var pkg = new Package { Id = "0805", BodyWidthMm = 3.2, BodyLengthMm = 1.6 };

        var frame = aligner.RenderSimulatedBottomFrame(
            pkg,
            simulatedOffsetXMm: 0.40,
            simulatedOffsetYMm: -0.25,
            simulatedAngleDeg: 7.5);

        var result = aligner.AlignFromFrame(frame);

        Assert.True(result.Success);
        Assert.InRange(Math.Abs(result.OffsetXMm - 0.40), 0, 0.12);
        Assert.InRange(Math.Abs(result.OffsetYMm - (-0.25)), 0, 0.12);
        Assert.InRange(Math.Abs(result.AngleErrorDeg - 7.5), 0, 1.5);
    }

    [Fact]
    public async Task ImageCamera_LoadsRealOpenPnPTestImageAndDetectsFiducials()
    {
        string imagePath = Path.GetFullPath(
            Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "OpenPnP.Wpf", "Assets", "pnp-test.png"));
        Assert.True(File.Exists(imagePath), $"Expected pnp-test.png at {imagePath}");

        var config = MachineConfiguration.CreateDefault();
        var fid1 = config.DemoBoard.Placements.First(p => p.Id == "FID1");
        var cameraPos = fid1.Location.Add(dx: 0.4, dy: -0.3);

        await using var camera = new ImageCamera(config.TopCamera, imagePath, () => cameraPos);
        var frame = await camera.CaptureSingleAsync();

        Assert.Equal(640, frame.Width);
        Assert.Equal(480, frame.Height);

        var locator = new FiducialLocator();
        var (circle, measured, _) = locator.DetectInFrame(frame, camera.UnitsPerPixelMm);

        Assert.NotNull(circle);
        Assert.True(fid1.Location.Distance2D(measured) < 0.5,
            $"Expected real pnp-test.png fiducial error < 0.5mm, actual={fid1.Location.Distance2D(measured):F3}mm (measured={measured}, expected={fid1.Location})");
    }
}

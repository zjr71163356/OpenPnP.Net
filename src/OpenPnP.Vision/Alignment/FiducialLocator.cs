using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Vision.Pipeline;

namespace OpenPnP.Vision.Alignment;

public sealed record FiducialMeasurement(
    string FiducialId,
    Location NominalLocation,
    Location MeasuredLocation,
    double ErrorMm,
    CameraFrame DebugFrame);

public sealed record BoardCalibrationResult(
    BoardTransform Transform,
    IReadOnlyList<FiducialMeasurement> Measurements);

/// <summary>
/// PCB Mark 点定位与板位仿射纠偏引擎（对标 OpenPnP ReferenceFiducialLocator）。
/// </summary>
public sealed class FiducialLocator
{
    public VisionPipeline Pipeline { get; }

    public FiducialLocator(VisionPipeline? customPipeline = null)
    {
        Pipeline = customPipeline ?? CreateDefaultPipeline();
    }

    public static VisionPipeline CreateDefaultPipeline() =>
        new VisionPipeline("Fiducial Circle Pipeline")
            .AddStage(new ConvertGrayStage())
            .AddStage(new GaussianBlurStage { KernelSize = 5 })
            .AddStage(new ThresholdStage { ThresholdValue = 165, UseOtsu = false })
            .AddStage(new MorphologyStage { KernelSize = 3 })
            .AddStage(new DetectFiducialCircleStage { MinRadiusPx = 6, MaxRadiusPx = 40, MinCircularity = 0.65 })
            .AddStage(new DrawDebugOverlayStage());

    public (DetectedCircle? Circle, Location MeasuredLocation, VisionPipelineRunResult RunResult)
        DetectInFrame(CameraFrame frame, double unitsPerPixelMm, bool captureStageSnapshots = false)
    {
        var run = Pipeline.Execute(frame, captureStageSnapshots);
        if (run.FinalModel is not DetectedCircle circle)
        {
            return (null, frame.CapturedAtLocation, run);
        }

        double dxPx = circle.CenterX - frame.Width * 0.5;
        double dyPx = frame.Height * 0.5 - circle.CenterY; // 图像 Y 向下，机台 Y 向上

        var measured = frame.CapturedAtLocation.Add(
            dx: dxPx * unitsPerPixelMm,
            dy: dyPx * unitsPerPixelMm);

        return (circle, measured, run);
    }

    public async Task<BoardCalibrationResult> CalibrateBoardAsync(
        IMachine machine,
        Board board,
        double speedFactor = 1.0,
        CancellationToken ct = default)
    {
        var fiducials = board.Placements
            .Where(p => p.Enabled && p.Type == PlacementType.Fiducial)
            .Take(2)
            .ToList();

        if (fiducials.Count < 2)
        {
            return new BoardCalibrationResult(BoardTransform.Identity, []);
        }

        var camera = machine.DefaultHead.DefaultCamera;
        var measurements = new List<FiducialMeasurement>(fiducials.Count);

        foreach (var fid in fiducials)
        {
            ct.ThrowIfCancellationRequested();
            await machine.MoveToAsync(fid.Location.Derive(z: 0), speedFactor, ct).ConfigureAwait(false);
            await Task.Delay(40, ct).ConfigureAwait(false);

            var frame = await camera.CaptureSingleAsync(ct).ConfigureAwait(false);
            var (circle, measured, run) = DetectInFrame(frame, camera.UnitsPerPixelMm);

            if (circle is null)
            {
                throw new InvalidOperationException($"Failed to detect fiducial '{fid.Id}' at {fid.Location}.");
            }

            double err = fid.Location.Distance2D(measured);
            measurements.Add(new FiducialMeasurement(fid.Id, fid.Location, measured, err, run.FinalPreviewFrame));
        }

        var transform = BoardTransform.SolveFromTwoPoints(
            measurements[0].NominalLocation, measurements[0].MeasuredLocation,
            measurements[1].NominalLocation, measurements[1].MeasuredLocation);

        return new BoardCalibrationResult(transform, measurements);
    }
}

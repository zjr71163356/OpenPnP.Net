using System.Runtime.InteropServices;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Spi;

namespace OpenPnP.Vision.Pipeline;

public sealed record DetectedCircle(double CenterX, double CenterY, double RadiusPx, double Circularity);

public sealed record DetectedRotatedRect(
    double CenterX,
    double CenterY,
    double WidthPx,
    double HeightPx,
    double AngleDeg);

public sealed record VisionStageResult(
    string StageName,
    bool Success,
    object? Model = null,
    string? Message = null,
    double ElapsedMs = 0,
    CameraFrame? PreviewSnapshot = null);

public sealed record VisionPipelineRunResult(
    IReadOnlyList<VisionStageResult> StageResults,
    object? FinalModel,
    CameraFrame FinalPreviewFrame);

/// <summary>
/// 确定性 OpenCV 非托管内存作用域：所有中间 Mat 统一由 ResourcesTracker 托管，离开 using 块立即释放。
/// </summary>
public sealed class VisionPipelineContext : IDisposable
{
    public ResourcesTracker Tracker { get; } = new();
    public Mat OriginalBgr { get; }
    public Mat WorkingImage { get; set; }
    public Location CapturedAtLocation { get; }
    public object? LastModel { get; set; }
    public Dictionary<string, object?> Properties { get; } = new(StringComparer.OrdinalIgnoreCase);

    public VisionPipelineContext(CameraFrame sourceFrame)
    {
        CapturedAtLocation = sourceFrame.CapturedAtLocation;

        using var bgra = new Mat(sourceFrame.Height, sourceFrame.Width, MatType.CV_8UC4);
        Marshal.Copy(sourceFrame.BgraPixels, 0, bgra.Data, sourceFrame.BgraPixels.Length);
        OriginalBgr = Tracker.NewMat();
        Cv2.CvtColor(bgra, OriginalBgr, ColorConversionCodes.BGRA2BGR);
        WorkingImage = Tracker.T(OriginalBgr.Clone());
    }

    public CameraFrame ExportWorkingAsBgraFrame()
    {
        using var bgra = new Mat();
        if (WorkingImage.Channels() == 1)
        {
            Cv2.CvtColor(WorkingImage, bgra, ColorConversionCodes.GRAY2BGRA);
        }
        else if (WorkingImage.Channels() == 3)
        {
            Cv2.CvtColor(WorkingImage, bgra, ColorConversionCodes.BGR2BGRA);
        }
        else
        {
            WorkingImage.CopyTo(bgra);
        }

        int stride = bgra.Width * 4;
        var bytes = new byte[stride * bgra.Height];
        Marshal.Copy(bgra.Data, bytes, 0, bytes.Length);

        return new CameraFrame(
            bgra.Width,
            bgra.Height,
            stride,
            bytes,
            CapturedAtLocation,
            DateTimeOffset.Now,
            0);
    }

    public void Dispose()
    {
        Tracker.Dispose();
    }
}

public interface IVisionStage
{
    string Name { get; }
    bool IsEnabled { get; set; }
    VisionStageResult Process(VisionPipelineContext context);
}

public sealed class VisionPipeline
{
    private readonly List<IVisionStage> _stages = [];

    public string Name { get; }
    public IReadOnlyList<IVisionStage> Stages => _stages;

    public VisionPipeline(string name = "Default Pipeline")
    {
        Name = name;
    }

    public VisionPipeline AddStage(IVisionStage stage)
    {
        _stages.Add(stage);
        return this;
    }

    public VisionPipelineRunResult Execute(CameraFrame frame, bool captureStageSnapshots = false)
    {
        using var ctx = new VisionPipelineContext(frame);
        var results = new List<VisionStageResult>(_stages.Count);

        foreach (var stage in _stages)
        {
            if (!stage.IsEnabled)
            {
                continue;
            }

            var sw = System.Diagnostics.Stopwatch.StartNew();
            var raw = stage.Process(ctx);
            sw.Stop();

            if (raw.Model is not null)
            {
                ctx.LastModel = raw.Model;
            }

            var snapshot = captureStageSnapshots ? ctx.ExportWorkingAsBgraFrame() : null;
            results.Add(raw with { ElapsedMs = sw.Elapsed.TotalMilliseconds, PreviewSnapshot = snapshot });
        }

        var finalPreview = ctx.ExportWorkingAsBgraFrame();
        return new VisionPipelineRunResult(results, ctx.LastModel, finalPreview);
    }
}

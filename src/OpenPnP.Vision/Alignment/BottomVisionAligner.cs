using System.Runtime.InteropServices;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Vision.Pipeline;

namespace OpenPnP.Vision.Alignment;

public sealed record BottomVisionResult(
    bool Success,
    double OffsetXMm,
    double OffsetYMm,
    double AngleErrorDeg,
    CameraFrame DebugFrame,
    string Message);

/// <summary>
/// 底部视觉对中模块（对标 OpenPnP ReferenceBottomVision）：
/// 通过下视相机识别吸嘴上元件的旋转矩形中心与角度偏差，返回精确贴装补偿值。
/// </summary>
public sealed class BottomVisionAligner
{
    public VisionPipeline Pipeline { get; }
    public double UnitsPerPixelMm { get; set; } = 0.04;

    public BottomVisionAligner(VisionPipeline? customPipeline = null)
    {
        Pipeline = customPipeline ?? CreateDefaultPipeline();
    }

    public static VisionPipeline CreateDefaultPipeline() =>
        new VisionPipeline("Bottom Vision MinAreaRect Pipeline")
            .AddStage(new ConvertGrayStage())
            .AddStage(new GaussianBlurStage { KernelSize = 5 })
            .AddStage(new ThresholdStage { UseOtsu = true })
            .AddStage(new MorphologyStage { KernelSize = 5 })
            .AddStage(new FindComponentMinAreaRectStage { MinAreaPx = 300 })
            .AddStage(new DrawDebugOverlayStage());

    /// <summary>
    /// 合成一张底部背光仿真相机图像（带可控偏心与角度误差），用于在无真机时闭环验证 OpenCV 对中算法。
    /// </summary>
    public CameraFrame RenderSimulatedBottomFrame(
        Package package,
        double simulatedOffsetXMm,
        double simulatedOffsetYMm,
        double simulatedAngleDeg,
        int width = 320,
        int height = 240)
    {
        using var mat = new Mat(height, width, MatType.CV_8UC4, new Scalar(18, 18, 22, 255));

        double cx = width * 0.5 + simulatedOffsetXMm / UnitsPerPixelMm;
        double cy = height * 0.5 - simulatedOffsetYMm / UnitsPerPixelMm;
        float wPx = (float)Math.Max(24, package.BodyWidthMm / UnitsPerPixelMm);
        float hPx = (float)Math.Max(14, package.BodyLengthMm / UnitsPerPixelMm);

        var rr = new RotatedRect(new Point2f((float)cx, (float)cy), new Size2f(wPx, hPx), (float)simulatedAngleDeg);
        Point[] pts = rr.Points().Select(p => new Point((int)Math.Round(p.X), (int)Math.Round(p.Y))).ToArray();

        // 模拟底部环形光源照亮的元件轮廓（高亮白银色）
        Cv2.FillConvexPoly(mat, pts, new Scalar(225, 232, 240, 255));

        int stride = width * 4;
        var bytes = new byte[stride * height];
        Marshal.Copy(mat.Data, bytes, 0, bytes.Length);
        return new CameraFrame(width, height, stride, bytes, Location.Zero, DateTimeOffset.Now, 0);
    }

    public BottomVisionResult AlignFromFrame(CameraFrame frame, bool captureStageSnapshots = false)
    {
        var run = Pipeline.Execute(frame, captureStageSnapshots);
        if (run.FinalModel is not DetectedRotatedRect rect)
        {
            return new BottomVisionResult(false, 0, 0, 0, run.FinalPreviewFrame, "Component contour not found.");
        }

        double offsetXMm = (rect.CenterX - frame.Width * 0.5) * UnitsPerPixelMm;
        double offsetYMm = (frame.Height * 0.5 - rect.CenterY) * UnitsPerPixelMm;
        double angleErrorDeg = rect.AngleDeg;

        return new BottomVisionResult(
            true,
            offsetXMm,
            offsetYMm,
            angleErrorDeg,
            run.FinalPreviewFrame,
            $"Aligned dX={offsetXMm:F3}mm, dY={offsetYMm:F3}mm, dC={angleErrorDeg:F2}°");
    }

    /// <summary>
    /// 旋转耦合 2D 偏心补偿（对标 OpenPnP ReferenceBottomVision）：
    /// 元件随吸嘴从拍照角 captureAngleDeg 旋转到目标贴装角时，其相对吸嘴轴心的偏心向量 (offsetX, offsetY) 会同步旋转，
    /// 需先对偏心向量做 2D 旋转变换后再从贴装目标坐标中减去。
    /// </summary>
    public static Location ComputeCompensatedPlacementLocation(
        Location boardCorrectedPlacement,
        BottomVisionResult visionResult,
        double captureAngleDeg = 0.0)
    {
        double targetNozzleAngle = Location.NormalizeAngle(boardCorrectedPlacement.Rotation - visionResult.AngleErrorDeg);
        double deltaPhiRad = (targetNozzleAngle - captureAngleDeg) * Math.PI / 180.0;

        double cos = Math.Cos(deltaPhiRad);
        double sin = Math.Sin(deltaPhiRad);

        double rotatedDx = visionResult.OffsetXMm * cos - visionResult.OffsetYMm * sin;
        double rotatedDy = visionResult.OffsetXMm * sin + visionResult.OffsetYMm * cos;

        return boardCorrectedPlacement.Derive(
            x: boardCorrectedPlacement.X - rotatedDx,
            y: boardCorrectedPlacement.Y - rotatedDy,
            rotation: targetNozzleAngle);
    }
}

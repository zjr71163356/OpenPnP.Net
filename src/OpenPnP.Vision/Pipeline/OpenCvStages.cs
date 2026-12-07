using OpenCvSharp;

namespace OpenPnP.Vision.Pipeline;

public sealed class ConvertGrayStage : IVisionStage
{
    public string Name => "ConvertGray";
    public bool IsEnabled { get; set; } = true;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        if (context.WorkingImage.Channels() == 1)
        {
            return new VisionStageResult(Name, true, Message: "Already single-channel");
        }

        var gray = context.Tracker.NewMat();
        Cv2.CvtColor(context.WorkingImage, gray, ColorConversionCodes.BGR2GRAY);
        context.WorkingImage = gray;
        return new VisionStageResult(Name, true, Message: "Converted BGR -> Gray");
    }
}

public sealed class GaussianBlurStage : IVisionStage
{
    public string Name => "GaussianBlur";
    public bool IsEnabled { get; set; } = true;
    public int KernelSize { get; set; } = 5;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        int k = Math.Max(3, KernelSize | 1);
        var blurred = context.Tracker.NewMat();
        Cv2.GaussianBlur(context.WorkingImage, blurred, new Size(k, k), 0);
        context.WorkingImage = blurred;
        return new VisionStageResult(Name, true, Message: $"Kernel {k}x{k}");
    }
}

public sealed class ThresholdStage : IVisionStage
{
    public string Name => "Threshold";
    public bool IsEnabled { get; set; } = true;
    public double ThresholdValue { get; set; } = 130;
    public bool UseOtsu { get; set; } = true;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat src = context.WorkingImage;
        if (src.Channels() != 1)
        {
            var gray = context.Tracker.NewMat();
            Cv2.CvtColor(src, gray, ColorConversionCodes.BGR2GRAY);
            src = gray;
        }

        var binary = context.Tracker.NewMat();
        var flags = ThresholdTypes.Binary | (UseOtsu ? ThresholdTypes.Otsu : 0);
        double actualThresh = Cv2.Threshold(src, binary, ThresholdValue, 255, flags);
        context.WorkingImage = binary;
        return new VisionStageResult(Name, true, Message: $"Threshold={actualThresh:F1}");
    }
}

public sealed class MorphologyStage : IVisionStage
{
    public string Name => "MorphologyClose";
    public bool IsEnabled { get; set; } = true;
    public int KernelSize { get; set; } = 3;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        using var kernel = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(KernelSize, KernelSize));
        var dst = context.Tracker.NewMat();
        Cv2.MorphologyEx(context.WorkingImage, dst, MorphTypes.Close, kernel);
        context.WorkingImage = dst;
        return new VisionStageResult(Name, true, Message: $"Close {KernelSize}x{KernelSize}");
    }
}

public sealed class CannyEdgeStage : IVisionStage
{
    public string Name => "CannyEdge";
    public bool IsEnabled { get; set; } = false;
    public double LowThreshold { get; set; } = 50;
    public double HighThreshold { get; set; } = 150;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        var edges = context.Tracker.NewMat();
        Cv2.Canny(context.WorkingImage, edges, LowThreshold, HighThreshold);
        context.WorkingImage = edges;
        return new VisionStageResult(Name, true, Message: $"Canny({LowThreshold},{HighThreshold})");
    }
}

/// <summary>
/// Mark 点圆心检测 Stage：结合轮廓面积、最小外接圆与圆度评分，定位距画面中心最近的圆形 Fiducial 亚像素质心。
/// </summary>
public sealed class DetectFiducialCircleStage : IVisionStage
{
    public string Name => "DetectFiducialCircle";
    public bool IsEnabled { get; set; } = true;
    public double MinRadiusPx { get; set; } = 4.0;
    public double MaxRadiusPx { get; set; } = 45.0;
    public double MinCircularity { get; set; } = 0.65;
    public double MaxDistanceFromCenterPx { get; set; } = 180.0;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat mask = context.WorkingImage;
        if (mask.Channels() != 1)
        {
            var gray = context.Tracker.NewMat();
            Cv2.CvtColor(mask, gray, ColorConversionCodes.BGR2GRAY);
            var bin = context.Tracker.NewMat();
            Cv2.Threshold(gray, bin, 45, 255, ThresholdTypes.Binary);
            mask = bin;
        }

        // 使用 RetrievalModes.List 以提取亮背景+黑色开窗环内部的铜质 Mark 点轮廓
        Cv2.FindContours(mask, out Point[][] contours, out _, RetrievalModes.List, ContourApproximationModes.ApproxSimple);

        double imgCx = mask.Width * 0.5;
        double imgCy = mask.Height * 0.5;
        DetectedCircle? best = null;
        double bestDist = double.MaxValue;

        foreach (var contour in contours)
        {
            double area = Cv2.ContourArea(contour);
            if (area < Math.PI * MinRadiusPx * MinRadiusPx * 0.6) continue;

            double perimeter = Cv2.ArcLength(contour, true);
            if (perimeter < 1e-6) continue;

            double circularity = 4.0 * Math.PI * area / (perimeter * perimeter);
            if (circularity < MinCircularity) continue;

            Cv2.MinEnclosingCircle(contour, out Point2f center, out float radius);
            if (radius < MinRadiusPx || radius > MaxRadiusPx) continue;

            var moments = Cv2.Moments(contour);
            double cx = moments.M00 > 1e-6 ? moments.M10 / moments.M00 : center.X;
            double cy = moments.M00 > 1e-6 ? moments.M01 / moments.M00 : center.Y;

            double dist = Math.Sqrt((cx - imgCx) * (cx - imgCx) + (cy - imgCy) * (cy - imgCy));
            if (dist <= MaxDistanceFromCenterPx && dist < bestDist)
            {
                bestDist = dist;
                best = new DetectedCircle(cx, cy, radius, circularity);
            }
        }

        if (best is null)
        {
            return new VisionStageResult(Name, false, Message: "No fiducial circle found");
        }

        return new VisionStageResult(
            Name,
            true,
            best,
            $"Circle ({best.CenterX:F1}, {best.CenterY:F1}) R={best.RadiusPx:F1}px Circ={best.Circularity:F2}");
    }
}

/// <summary>
/// 底部对中最小外接旋转矩形检测 Stage：提取元件主体轮廓并计算精确中心坐标与旋转偏差角度。
/// </summary>
public sealed class FindComponentMinAreaRectStage : IVisionStage
{
    public string Name => "FindMinAreaRect";
    public bool IsEnabled { get; set; } = true;
    public double MinAreaPx { get; set; } = 400.0;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat mask = context.WorkingImage;
        if (mask.Channels() != 1)
        {
            var gray = context.Tracker.NewMat();
            Cv2.CvtColor(mask, gray, ColorConversionCodes.BGR2GRAY);
            var bin = context.Tracker.NewMat();
            Cv2.Threshold(gray, bin, 0, 255, ThresholdTypes.Binary | ThresholdTypes.Otsu);
            mask = bin;
        }

        Cv2.FindContours(mask, out Point[][] contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxSimple);

        Point[]? largest = null;
        double maxArea = MinAreaPx;

        foreach (var contour in contours)
        {
            double area = Cv2.ContourArea(contour);
            if (area > maxArea)
            {
                maxArea = area;
                largest = contour;
            }
        }

        if (largest is null)
        {
            return new VisionStageResult(Name, false, Message: "No component contour found");
        }

        RotatedRect rect = Cv2.MinAreaRect(largest);
        double width = rect.Size.Width;
        double height = rect.Size.Height;
        double angle = rect.Angle;

        // 规范化角度，使长边与 X 轴对齐在 [-45°, 45°] 或 [-90°, 90°] 区间
        if (width < height)
        {
            (width, height) = (height, width);
            angle -= 90.0;
        }
        while (angle > 90.0) angle -= 180.0;
        while (angle <= -90.0) angle += 180.0;

        var model = new DetectedRotatedRect(rect.Center.X, rect.Center.Y, width, height, angle);
        context.Properties["RotatedRect"] = rect;

        return new VisionStageResult(
            Name,
            true,
            model,
            $"Rect ({model.CenterX:F1}, {model.CenterY:F1}) {model.WidthPx:F1}x{model.HeightPx:F1}px Ang={model.AngleDeg:F2}°");
    }
}

/// <summary>
/// 在彩色原图上叠加识别结果（绿色圆形靶标或黄色旋转外接框），供 WPF 视觉调试器直观查看。
/// </summary>
public sealed class DrawDebugOverlayStage : IVisionStage
{
    public string Name => "DrawDebugOverlay";
    public bool IsEnabled { get; set; } = true;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        var canvas = context.Tracker.T(context.OriginalBgr.Clone());

        if (context.LastModel is DetectedCircle c)
        {
            var center = new Point((int)Math.Round(c.CenterX), (int)Math.Round(c.CenterY));
            Cv2.Circle(canvas, center, (int)Math.Round(c.RadiusPx), new Scalar(0, 255, 120), 2);
            Cv2.DrawMarker(canvas, center, new Scalar(0, 230, 255), MarkerTypes.Cross, 18, 2);
            Cv2.PutText(canvas, $"FID ({c.CenterX:F1},{c.CenterY:F1})", new Point(center.X + 12, Math.Max(20, center.Y - 10)),
                HersheyFonts.HersheySimplex, 0.5, new Scalar(0, 255, 120), 1);
        }
        else if (context.LastModel is DetectedRotatedRect r &&
                 context.Properties.TryGetValue("RotatedRect", out var obj) &&
                 obj is RotatedRect rr)
        {
            Point2f[] pts = rr.Points();
            Point[] intPts = pts.Select(p => new Point((int)Math.Round(p.X), (int)Math.Round(p.Y))).ToArray();
            Cv2.Polylines(canvas, [intPts], isClosed: true, new Scalar(0, 220, 255), 2);
            var center = new Point((int)Math.Round(r.CenterX), (int)Math.Round(r.CenterY));
            Cv2.DrawMarker(canvas, center, new Scalar(80, 255, 80), MarkerTypes.Cross, 16, 2);
            Cv2.PutText(canvas, $"ALIGN Ang:{r.AngleDeg:F2}deg", new Point(12, 28),
                HersheyFonts.HersheySimplex, 0.6, new Scalar(0, 220, 255), 2);
        }

        else if (context.LastModel is DetectedTemplateMatch tm)
        {
            var rect = new Rect(tm.TopLeftX, tm.TopLeftY, tm.TemplateWidth, tm.TemplateHeight);
            Cv2.Rectangle(canvas, rect, new Scalar(0, 255, 120), 2);
            var center = new Point((int)Math.Round(tm.CenterX), (int)Math.Round(tm.CenterY));
            Cv2.DrawMarker(canvas, center, new Scalar(0, 230, 255), MarkerTypes.Cross, 16, 2);
            Cv2.PutText(canvas, $"MATCH {tm.Score:F3}", new Point(rect.X, Math.Max(18, rect.Y - 6)),
                HersheyFonts.HersheySimplex, 0.5, new Scalar(0, 255, 120), 1);
        }

        context.WorkingImage = canvas;
        return new VisionStageResult(Name, true, context.LastModel, "Overlay rendered");
    }
}

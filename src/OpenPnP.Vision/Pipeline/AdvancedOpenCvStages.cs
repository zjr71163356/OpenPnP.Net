using OpenCvSharp;

namespace OpenPnP.Vision.Pipeline;

public sealed record DetectedTemplateMatch(
    double CenterX,
    double CenterY,
    double Score,
    int TemplateWidth,
    int TemplateHeight,
    int TopLeftX,
    int TopLeftY);

/// <summary>
/// ROI 感兴趣区域裁剪 Stage：可按中心窗口或指定矩形裁剪处理区域，并在 Context 中记录偏移量以便还原全图坐标。
/// </summary>
public sealed class RoiCropStage : IVisionStage
{
    public string Name => "RoiCrop";
    public bool IsEnabled { get; set; } = true;
    public bool CenterCrop { get; set; } = true;
    public int X { get; set; }
    public int Y { get; set; }
    public int Width { get; set; } = 240;
    public int Height { get; set; } = 240;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat src = context.WorkingImage;
        int w = Math.Clamp(Width, 16, src.Width);
        int h = Math.Clamp(Height, 16, src.Height);
        int x = CenterCrop ? (src.Width - w) / 2 : Math.Clamp(X, 0, src.Width - w);
        int y = CenterCrop ? (src.Height - h) / 2 : Math.Clamp(Y, 0, src.Height - h);

        var rect = new Rect(x, y, w, h);
        var cropped = context.Tracker.T(new Mat(src, rect).Clone());
        context.WorkingImage = cropped;

        int prevOffX = context.Properties.TryGetValue("RoiOffsetX", out var ox) && ox is int ix ? ix : 0;
        int prevOffY = context.Properties.TryGetValue("RoiOffsetY", out var oy) && oy is int iy ? iy : 0;
        context.Properties["RoiOffsetX"] = prevOffX + x;
        context.Properties["RoiOffsetY"] = prevOffY + y;

        return new VisionStageResult(Name, true, rect, $"ROI ({x},{y}) {w}x{h}");
    }
}

/// <summary>
/// 归一化互相关模板匹配 Stage（Cv2.MatchTemplate + CCoeffNormed）：
/// 适用于复杂反光 PCB、非规则丝印 Mark 点或异形芯片特征定位。
/// </summary>
public sealed class TemplateMatchStage : IVisionStage
{
    private readonly Mat _template;

    public string Name => "TemplateMatch";
    public bool IsEnabled { get; set; } = true;
    public double MinScore { get; set; } = 0.75;

    public TemplateMatchStage(Mat templateImage)
    {
        if (templateImage.Empty())
        {
            throw new ArgumentException("Template image cannot be empty.", nameof(templateImage));
        }
        _template = templateImage.Clone();
    }

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat search = context.WorkingImage;
        Mat template = _template;

        // 自动对齐通道数（灰度或 BGR）
        if (search.Channels() != template.Channels())
        {
            if (search.Channels() == 1 && template.Channels() == 3)
            {
                var tGray = context.Tracker.NewMat();
                Cv2.CvtColor(template, tGray, ColorConversionCodes.BGR2GRAY);
                template = tGray;
            }
            else if (search.Channels() == 3 && template.Channels() == 1)
            {
                var sGray = context.Tracker.NewMat();
                Cv2.CvtColor(search, sGray, ColorConversionCodes.BGR2GRAY);
                search = sGray;
            }
        }

        if (template.Width > search.Width || template.Height > search.Height)
        {
            return new VisionStageResult(Name, false, Message: "Template is larger than search image.");
        }

        var result = context.Tracker.NewMat();
        Cv2.MatchTemplate(search, template, result, TemplateMatchModes.CCoeffNormed);
        Cv2.MinMaxLoc(result, out _, out double maxVal, out _, out Point maxLoc);

        int roiOffX = context.Properties.TryGetValue("RoiOffsetX", out var ox) && ox is int ix ? ix : 0;
        int roiOffY = context.Properties.TryGetValue("RoiOffsetY", out var oy) && oy is int iy ? iy : 0;

        int fullTopLeftX = maxLoc.X + roiOffX;
        int fullTopLeftY = maxLoc.Y + roiOffY;
        double centerX = fullTopLeftX + template.Width * 0.5;
        double centerY = fullTopLeftY + template.Height * 0.5;

        var match = new DetectedTemplateMatch(centerX, centerY, maxVal, template.Width, template.Height, fullTopLeftX, fullTopLeftY);
        bool ok = maxVal >= MinScore;

        return new VisionStageResult(
            Name,
            ok,
            ok ? match : null,
            $"Match ({centerX:F1}, {centerY:F1}) Score={maxVal:F3} {(ok ? "OK" : $"< {MinScore:F2}")}");
    }
}

/// <summary>
/// 相机镜头畸变矫正 Stage（Cv2.Undistort）：
/// 基于 3x3 内参矩阵（Fx, Fy, Cx, Cy）与 5 参数 Brown-Conrady 畸变系数（K1, K2, P1, P2, K3）实时消除广角桶形/枕形畸变。
/// </summary>
public sealed class UndistortStage : IVisionStage
{
    public string Name => "Undistort";
    public bool IsEnabled { get; set; } = true;

    public double Fx { get; set; } = 600.0;
    public double Fy { get; set; } = 600.0;
    public double? Cx { get; set; }
    public double? Cy { get; set; }

    public double K1 { get; set; } = -0.15;
    public double K2 { get; set; } = 0.02;
    public double P1 { get; set; } = 0.0;
    public double P2 { get; set; } = 0.0;
    public double K3 { get; set; } = 0.0;

    public VisionStageResult Process(VisionPipelineContext context)
    {
        Mat src = context.WorkingImage;
        double cx = Cx ?? src.Width * 0.5;
        double cy = Cy ?? src.Height * 0.5;

        using var cameraMatrix = new Mat(3, 3, MatType.CV_64FC1);
        cameraMatrix.Set(0, 0, Fx); cameraMatrix.Set(0, 1, 0.0); cameraMatrix.Set(0, 2, cx);
        cameraMatrix.Set(1, 0, 0.0); cameraMatrix.Set(1, 1, Fy); cameraMatrix.Set(1, 2, cy);
        cameraMatrix.Set(2, 0, 0.0); cameraMatrix.Set(2, 1, 0.0); cameraMatrix.Set(2, 2, 1.0);

        using var distCoeffs = new Mat(1, 5, MatType.CV_64FC1);
        distCoeffs.Set(0, 0, K1);
        distCoeffs.Set(0, 1, K2);
        distCoeffs.Set(0, 2, P1);
        distCoeffs.Set(0, 3, P2);
        distCoeffs.Set(0, 4, K3);

        var undistorted = context.Tracker.NewMat();
        Cv2.Undistort(src, undistorted, cameraMatrix, distCoeffs);
        context.WorkingImage = undistorted;

        return new VisionStageResult(Name, true, Message: $"Undistort K1={K1:F3} K2={K2:F3}");
    }
}

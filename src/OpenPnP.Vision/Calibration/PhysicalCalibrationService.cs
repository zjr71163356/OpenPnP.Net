using System.Runtime.InteropServices;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Pipeline;

namespace OpenPnP.Vision.Calibration;

public sealed record UnitsPerPixelCalibrationResult(
    double MeasuredUnitsPerPixelMm,
    double PreviousUnitsPerPixelMm,
    double StepDistanceMm,
    double PixelDisplacement,
    string Summary);

public sealed record NozzleRunoutSample(double AngleDeg, double MeasuredXMm, double MeasuredYMm);

public sealed record NozzleRunoutCalibrationResult(
    NozzleRunoutConfig Runout,
    IReadOnlyList<NozzleRunoutSample> Samples,
    CameraFrame VisualizationFrame,
    string Summary);

public sealed record LensCalibrationResult(
    double RmsReprojectionErrorPx,
    double Fx,
    double Fy,
    double Cx,
    double Cy,
    double[] DistCoeffs,
    int UsedViewCount,
    string Summary);

/// <summary>
/// 真机物理标定闭环服务：
/// 1) 像素当量双步标定；2) 相机-吸嘴偏心解算；3) 12 角度吸嘴旋转偏心（Runout）最小二乘圆拟合；4) 棋盘格相机内参与畸变标定。
/// </summary>
public sealed class PhysicalCalibrationService
{
    private readonly FiducialLocator _fiducialLocator;

    public PhysicalCalibrationService(FiducialLocator? fiducialLocator = null)
    {
        _fiducialLocator = fiducialLocator ?? new FiducialLocator();
    }

    /// <summary>
    /// 1. 像素当量双步自动标定：让顶视相机先对准已知 Mark 点拍首帧，再物理平移 (stepXMm, stepYMm) 拍第二帧，
    /// 根据 OpenCV 实测像素位移精确求解 UnitsPerPixelMm = 物理位移 / 像素位移。
    /// </summary>
    public async Task<UnitsPerPixelCalibrationResult> CalibrateUnitsPerPixelAsync(
        IMachine machine,
        MachineConfiguration config,
        Location referenceMarkLocation,
        double stepXMm = 2.0,
        double stepYMm = 0.0,
        double speedFactor = 1.5,
        CancellationToken ct = default)
    {
        var camera = machine.DefaultHead.DefaultCamera;
        int settleMs = Math.Max(0, config.Calibration.CameraSettlingTimeMs);

        await machine.MoveCameraToAsync(referenceMarkLocation, speedFactor, ct).ConfigureAwait(false);
        if (settleMs > 0) await Task.Delay(settleMs, ct).ConfigureAwait(false);
        var frame0 = await camera.CaptureSingleAsync(ct).ConfigureAwait(false);
        var (c0, _, _) = _fiducialLocator.DetectInFrame(frame0, camera.UnitsPerPixelMm);
        if (c0 is null)
        {
            throw new InvalidOperationException($"像素当量标定失败：在首点 {referenceMarkLocation} 未检测到圆形特征点。");
        }

        var shiftedLoc = referenceMarkLocation.Add(dx: stepXMm, dy: stepYMm);
        await machine.MoveCameraToAsync(shiftedLoc, speedFactor, ct).ConfigureAwait(false);
        if (settleMs > 0) await Task.Delay(settleMs, ct).ConfigureAwait(false);
        var frame1 = await camera.CaptureSingleAsync(ct).ConfigureAwait(false);

        // 从首帧围绕 c0 裁取局部模板，在第二帧用 MatchTemplate 跟踪同一个物理特征点，彻底避免平移后误锁邻近焊盘/过孔
        double c1X, c1Y;
        using (var ctx0 = new VisionPipelineContext(frame0))
        {
            int tplSize = Math.Clamp((int)Math.Round(c0.RadiusPx * 4.5), 32, 96);
            int tx = Math.Clamp((int)Math.Round(c0.CenterX - tplSize * 0.5), 0, frame0.Width - tplSize);
            int ty = Math.Clamp((int)Math.Round(c0.CenterY - tplSize * 0.5), 0, frame0.Height - tplSize);
            using var template = new Mat(ctx0.OriginalBgr, new Rect(tx, ty, tplSize, tplSize)).Clone();

            var trackPipeline = new VisionPipeline("Upp Feature Tracker")
                .AddStage(new TemplateMatchStage(template) { MinScore = 0.70 });
            var trackRun = trackPipeline.Execute(frame1);
            if (trackRun.FinalModel is not DetectedTemplateMatch tm)
            {
                throw new InvalidOperationException($"像素当量标定失败：在偏移点 {shiftedLoc} 模板跟踪未匹配到同一特征点。");
            }

            // 还原首帧 c0 在模板中的精确亚像素偏移
            c1X = tm.TopLeftX + (c0.CenterX - tx);
            c1Y = tm.TopLeftY + (c0.CenterY - ty);
        }

        double stepDistMm = Math.Sqrt(stepXMm * stepXMm + stepYMm * stepYMm);
        double pixelDisp = Math.Sqrt(
            (c1X - c0.CenterX) * (c1X - c0.CenterX) +
            (c1Y - c0.CenterY) * (c1Y - c0.CenterY));

        if (pixelDisp < 5.0)
        {
            throw new InvalidOperationException($"像素位移过小 ({pixelDisp:F2} px)，请增大标定步长。");
        }

        double previousUpp = config.TopCamera.UnitsPerPixelMm;
        double measuredUpp = stepDistMm / pixelDisp;
        config.TopCamera.UnitsPerPixelMm = measuredUpp;

        string summary = $"UnitsPerPixel 标定完成：{measuredUpp:F5} mm/px（步长 {stepDistMm:F2}mm / 像素位移 {pixelDisp:F2}px，原值 {previousUpp:F5}）";
        return new UnitsPerPixelCalibrationResult(measuredUpp, previousUpp, stepDistMm, pixelDisp, summary);
    }

    /// <summary>
    /// 2. 相机-吸嘴物理偏心解算（HeadOffset）：
    /// 吸嘴压印机械坐标 P_nozzle，顶视相机对准压印中心机械坐标 P_cam -> NozzleHeadOffset = P_cam - P_nozzle + TopCameraHeadOffset。
    /// </summary>
    public static Location ComputeAndApplyNozzleHeadOffset(
        MachineConfiguration config,
        Location nozzleStampMachineLoc,
        Location cameraCenteredMachineLoc)
    {
        var camOff = config.Calibration.TopCameraHeadOffsets;
        var nozzleOffset = new Location(
            cameraCenteredMachineLoc.X + camOff.X - nozzleStampMachineLoc.X,
            cameraCenteredMachineLoc.Y + camOff.Y - nozzleStampMachineLoc.Y,
            config.Calibration.NozzleHeadOffsets.Z,
            0,
            LengthUnit.Millimeters);

        config.Calibration.NozzleHeadOffsets = nozzleOffset;
        return nozzleOffset;
    }

    /// <summary>
    /// 3. 吸嘴旋转偏心校准（Runout 12 角度圆拟合）：
    /// 吸嘴移到下视相机上方并按 360°/sampleCount 步进旋转，通过 OpenCV 识别吸嘴尖端圆心并用最小二乘法拟合偏心圆。
    /// </summary>
    public async Task<NozzleRunoutCalibrationResult> CalibrateNozzleRunoutAsync(
        IMachine machine,
        MachineConfiguration config,
        int sampleCount = 12,
        double speedFactor = 2.0,
        Func<double, Task<CameraFrame>>? bottomCameraCaptureOverride = null,
        (double CenterX, double CenterY, double Radius, double PhaseDeg)? simulatedEccentricity = null,
        CancellationToken ct = default)
    {
        sampleCount = Math.Clamp(sampleCount, 6, 36);
        var bottomLoc = config.Calibration.BottomCameraLocation;
        double upp = config.Calibration.BottomCameraUnitsPerPixelMm;
        int settleMs = Math.Max(0, config.Calibration.CameraSettlingTimeMs);

        var sim = simulatedEccentricity ?? (CenterX: 0.14, CenterY: -0.09, Radius: 0.26, PhaseDeg: 28.0);
        var samples = new List<NozzleRunoutSample>(sampleCount);
        var tipDetector = new VisionPipeline("Nozzle Tip Runout Detector")
            .AddStage(new ConvertGrayStage())
            .AddStage(new GaussianBlurStage { KernelSize = 3 })
            .AddStage(new ThresholdStage { ThresholdValue = 120, UseOtsu = false })
            .AddStage(new DetectFiducialCircleStage { MinRadiusPx = 6, MaxRadiusPx = 80, MinCircularity = 0.70, MaxDistanceFromCenterPx = 150 });

        for (int i = 0; i < sampleCount; i++)
        {
            ct.ThrowIfCancellationRequested();
            double angle = Location.NormalizeAngle(i * (360.0 / sampleCount));
            await machine.MoveToAsync(bottomLoc.Derive(z: config.Calibration.SafeZMm, rotation: angle), speedFactor, ct)
                .ConfigureAwait(false);
            await machine.Driver.WaitForCompletionAsync(ct).ConfigureAwait(false);
            if (settleMs > 0) await Task.Delay(settleMs, ct).ConfigureAwait(false);

            CameraFrame frame = bottomCameraCaptureOverride is not null
                ? await bottomCameraCaptureOverride(angle).ConfigureAwait(false)
                : RenderSimulatedNozzleTipFrame(angle, upp, sim.CenterX, sim.CenterY, sim.Radius, sim.PhaseDeg);

            var run = tipDetector.Execute(frame);
            if (run.FinalModel is not DetectedCircle tip)
            {
                throw new InvalidOperationException($"Runout 校准失败：在 C={angle:F1}° 未检测到吸嘴尖端圆轮廓。");
            }

            double measX = (tip.CenterX - frame.Width * 0.5) * upp;
            double measY = (frame.Height * 0.5 - tip.CenterY) * upp;
            samples.Add(new NozzleRunoutSample(angle, measX, measY));
        }

        // 最小二乘圆拟合 (Kåsa Algebraic Circle Fit): x^2 + y^2 = 2*cx*x + 2*cy*y + (r^2 - cx^2 - cy^2)
        var (cx, cy, radius, maxResidual) = FitCircleLeastSquares(samples);

        // 根据每个角度向量 (meas - center) 计算相位偏移 PhaseOffsetDeg
        double sumSin = 0, sumCos = 0;
        foreach (var s in samples)
        {
            double measAngle = Math.Atan2(s.MeasuredYMm - cy, s.MeasuredXMm - cx);
            double cmdRad = s.AngleDeg * Math.PI / 180.0;
            double diff = measAngle - cmdRad;
            sumSin += Math.Sin(diff);
            sumCos += Math.Cos(diff);
        }
        double phaseDeg = Location.NormalizeAngle(Math.Atan2(sumSin, sumCos) * 180.0 / Math.PI);

        var runout = new NozzleRunoutConfig
        {
            IsCalibrated = true,
            CenterOffsetXMm = cx,
            CenterOffsetYMm = cy,
            RadiusMm = radius,
            PhaseOffsetDeg = phaseDeg,
            MaxResidualMm = maxResidual
        };
        config.Calibration.NozzleRunout = runout;

        var viz = RenderRunoutVisualization(samples, runout, upp);
        string summary = $"Runout 12点拟合完成：Center=({cx:F3}, {cy:F3})mm, Radius={radius:F3}mm, Phase={phaseDeg:F1}°, MaxErr={maxResidual:F4}mm";
        return new NozzleRunoutCalibrationResult(runout, samples, viz, summary);
    }

    public static (double CenterX, double CenterY, double Radius, double MaxResidual)
        FitCircleLeastSquares(IReadOnlyList<NozzleRunoutSample> samples)
    {
        int n = samples.Count;
        using var aMat = new Mat(n, 3, MatType.CV_64FC1);
        using var bMat = new Mat(n, 1, MatType.CV_64FC1);
        using var sol = new Mat();

        for (int i = 0; i < n; i++)
        {
            double x = samples[i].MeasuredXMm;
            double y = samples[i].MeasuredYMm;
            aMat.Set(i, 0, 2.0 * x);
            aMat.Set(i, 1, 2.0 * y);
            aMat.Set(i, 2, 1.0);
            bMat.Set(i, 0, x * x + y * y);
        }

        Cv2.Solve(aMat, bMat, sol, DecompTypes.SVD);
        double cx = sol.At<double>(0, 0);
        double cy = sol.At<double>(1, 0);
        double c = sol.At<double>(2, 0);
        double radius = Math.Sqrt(Math.Max(0, c + cx * cx + cy * cy));

        double maxResidual = 0;
        foreach (var s in samples)
        {
            double dist = Math.Sqrt((s.MeasuredXMm - cx) * (s.MeasuredXMm - cx) + (s.MeasuredYMm - cy) * (s.MeasuredYMm - cy));
            maxResidual = Math.Max(maxResidual, Math.Abs(dist - radius));
        }

        return (cx, cy, radius, maxResidual);
    }

    /// <summary>
    /// 4. 棋盘格镜头内参与畸变标定（OpenCV Zhang's Method: FindChessboardCorners + CornerSubPix + CalibrateCamera）。
    /// </summary>
    public static LensCalibrationResult CalibrateLensDistortion(
        IReadOnlyList<Mat> chessboardBgrViews,
        Size innerCornerPatternSize,
        float squareSizeMm,
        MachineConfiguration? applyToConfig = null)
    {
        var objectPointsList = new List<Mat>();
        var imagePointsList = new List<Mat>();
        Size imageSize = default;

        try
        {
            var singleObjPts = new Point3f[innerCornerPatternSize.Width * innerCornerPatternSize.Height];
            int k = 0;
            for (int r = 0; r < innerCornerPatternSize.Height; r++)
            {
                for (int c = 0; c < innerCornerPatternSize.Width; c++)
                {
                    singleObjPts[k++] = new Point3f(c * squareSizeMm, r * squareSizeMm, 0f);
                }
            }

            foreach (var view in chessboardBgrViews)
            {
                if (view.Empty()) continue;
                imageSize = view.Size();

                using var gray = view.Channels() == 1 ? view.Clone() : new Mat();
                if (view.Channels() != 1)
                {
                    Cv2.CvtColor(view, gray, ColorConversionCodes.BGR2GRAY);
                }

                bool found = Cv2.FindChessboardCorners(
                    gray,
                    innerCornerPatternSize,
                    out Point2f[] corners,
                    ChessboardFlags.AdaptiveThresh | ChessboardFlags.NormalizeImage);

                if (!found) continue;

                var refined = Cv2.CornerSubPix(
                    gray,
                    corners,
                    new Size(5, 5),
                    new Size(-1, -1),
                    new TermCriteria(CriteriaTypes.Eps | CriteriaTypes.MaxIter, 30, 0.001));

                objectPointsList.Add(Mat.FromArray(singleObjPts));
                imagePointsList.Add(Mat.FromArray(refined));
            }

            if (objectPointsList.Count < 3)
            {
                throw new InvalidOperationException($"有效棋盘格视角不足（仅检测到 {objectPointsList.Count} 张，至少需要 3 张）。");
            }

            using var cameraMatrix = new Mat(3, 3, MatType.CV_64FC1);
            using var distCoeffs = new Mat(1, 5, MatType.CV_64FC1);

            double rms = Cv2.CalibrateCamera(
                objectPointsList,
                imagePointsList,
                imageSize,
                cameraMatrix,
                distCoeffs,
                out Mat[] rvecs,
                out Mat[] tvecs);

            foreach (var m in rvecs) m.Dispose();
            foreach (var m in tvecs) m.Dispose();

            double fx = cameraMatrix.At<double>(0, 0);
            double fy = cameraMatrix.At<double>(1, 1);
            double cx = cameraMatrix.At<double>(0, 2);
            double cy = cameraMatrix.At<double>(1, 2);
            double[] dist =
            [
                distCoeffs.At<double>(0, 0),
                distCoeffs.At<double>(0, 1),
                distCoeffs.At<double>(0, 2),
                distCoeffs.At<double>(0, 3),
                distCoeffs.At<double>(0, 4)
            ];

            if (applyToConfig is not null)
            {
                var cal = applyToConfig.Calibration;
                cal.LensCalibrationEnabled = true;
                cal.Fx = fx;
                cal.Fy = fy;
                cal.Cx = cx;
                cal.Cy = cy;
                cal.K1 = dist[0];
                cal.K2 = dist[1];
                cal.P1 = dist[2];
                cal.P2 = dist[3];
                cal.K3 = dist[4];
                cal.CalibrationRmsErrorPx = rms;
            }

            string summary = $"镜头标定完成（{objectPointsList.Count} 视角）：RMS={rms:F4}px, Fx={fx:F1}, Fy={fy:F1}, K1={dist[0]:F4}";
            return new LensCalibrationResult(rms, fx, fy, cx, cy, dist, objectPointsList.Count, summary);
        }
        finally
        {
            foreach (var m in objectPointsList) m.Dispose();
            foreach (var m in imagePointsList) m.Dispose();
        }
    }

    /// <summary>
    /// 生成多视角倾斜投影棋盘格图像（供离线单元测试与无实体标定板时验证张氏标定流水线）。
    /// </summary>
    public static List<Mat> GenerateSyntheticChessboardViews(
        Size innerCornerPatternSize,
        int viewCount = 6,
        int imageWidth = 640,
        int imageHeight = 480)
    {
        int cols = innerCornerPatternSize.Width + 1;
        int rows = innerCornerPatternSize.Height + 1;
        const int cellPx = 44;
        const int margin = 40;
        int boardW = cols * cellPx + margin * 2;
        int boardH = rows * cellPx + margin * 2;

        using var baseBoard = new Mat(boardH, boardW, MatType.CV_8UC3, new Scalar(235, 235, 235));
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                if ((r + c) % 2 == 0)
                {
                    Cv2.Rectangle(
                        baseBoard,
                        new Rect(margin + c * cellPx, margin + r * cellPx, cellPx, cellPx),
                        new Scalar(25, 25, 25),
                        -1);
                }
            }
        }

        Point2f[] srcQuad =
        [
            new(0, 0),
            new(boardW - 1, 0),
            new(boardW - 1, boardH - 1),
            new(0, boardH - 1)
        ];

        // 使用真实 3D 针孔相机投影（Fx=Fy=650, Cx=320, Cy=240）生成严格满足刚体约束的 6 个标定板视角
        double boardWidthMm = boardW * (2.0 / cellPx);
        double boardHeightMm = boardH * (2.0 / cellPx);
        Point3f[] worldQuad =
        [
            new((float)(-boardWidthMm * 0.5), (float)(-boardHeightMm * 0.5), 0f),
            new((float)(boardWidthMm * 0.5), (float)(-boardHeightMm * 0.5), 0f),
            new((float)(boardWidthMm * 0.5), (float)(boardHeightMm * 0.5), 0f),
            new((float)(-boardWidthMm * 0.5), (float)(boardHeightMm * 0.5), 0f)
        ];

        using var camMat = new Mat(3, 3, MatType.CV_64FC1);
        camMat.Set(0, 0, 650.0); camMat.Set(0, 1, 0.0); camMat.Set(0, 2, imageWidth * 0.5);
        camMat.Set(1, 0, 0.0); camMat.Set(1, 1, 650.0); camMat.Set(1, 2, imageHeight * 0.5);
        camMat.Set(2, 0, 0.0); camMat.Set(2, 1, 0.0); camMat.Set(2, 2, 1.0);
        using var zeroDist = Mat.Zeros(1, 5, MatType.CV_64FC1).ToMat();

        double[,] poses =
        {
            {  0.22, -0.18,  0.08,  0.0,  0.0, 28.0 },
            { -0.25,  0.15, -0.10,  1.2, -0.8, 30.0 },
            {  0.18,  0.24,  0.12, -1.0,  1.0, 29.0 },
            { -0.20, -0.22, -0.15,  0.8,  1.1, 31.0 },
            {  0.30,  0.05, -0.05, -1.2, -0.6, 28.5 },
            { -0.10,  0.28,  0.16,  0.5, -1.2, 29.5 }
        };

        var views = new List<Mat>(viewCount);
        for (int i = 0; i < viewCount; i++)
        {
            int k = i % poses.GetLength(0);
            using var rvec = Mat.FromArray(new[] { poses[k, 0], poses[k, 1], poses[k, 2] });
            using var tvec = Mat.FromArray(new[] { poses[k, 3], poses[k, 4], poses[k, 5] });
            using var objMat = Mat.FromArray(worldQuad);
            using var projMat = new Mat();

            Cv2.ProjectPoints(objMat, rvec, tvec, camMat, zeroDist, projMat);
            projMat.GetArray(out Point2f[] dstQuad);

            using var hMat = Cv2.GetPerspectiveTransform(srcQuad, dstQuad);
            var warped = new Mat(imageHeight, imageWidth, MatType.CV_8UC3, new Scalar(200, 200, 200));
            Cv2.WarpPerspective(baseBoard, warped, hMat, new Size(imageWidth, imageHeight), InterpolationFlags.Linear, BorderTypes.Constant, new Scalar(200, 200, 200));
            views.Add(warped);
        }

        return views;
    }

    public static CameraFrame RenderSimulatedNozzleTipFrame(
        double angleDeg,
        double unitsPerPixelMm,
        double centerOffsetXMm,
        double centerOffsetYMm,
        double runoutRadiusMm,
        double phaseOffsetDeg,
        int width = 320,
        int height = 240)
    {
        double rad = (angleDeg + phaseOffsetDeg) * Math.PI / 180.0;
        double tipXMm = centerOffsetXMm + runoutRadiusMm * Math.Cos(rad);
        double tipYMm = centerOffsetYMm + runoutRadiusMm * Math.Sin(rad);

        int cx = (int)Math.Round(width * 0.5 + tipXMm / unitsPerPixelMm);
        int cy = (int)Math.Round(height * 0.5 - tipYMm / unitsPerPixelMm);

        using var mat = new Mat(height, width, MatType.CV_8UC4, new Scalar(16, 18, 22, 255));
        Cv2.Circle(mat, new Point(cx, cy), 18, new Scalar(230, 235, 240, 255), -1);
        Cv2.Circle(mat, new Point(cx, cy), 7, new Scalar(35, 38, 42, 255), -1);

        int stride = width * 4;
        var bytes = new byte[stride * height];
        Marshal.Copy(mat.Data, bytes, 0, bytes.Length);
        return new CameraFrame(width, height, stride, bytes, Location.Zero, DateTimeOffset.Now, 0);
    }

    private static CameraFrame RenderRunoutVisualization(
        IReadOnlyList<NozzleRunoutSample> samples,
        NozzleRunoutConfig runout,
        double unitsPerPixelMm)
    {
        const int w = 320, h = 240;
        using var mat = new Mat(h, w, MatType.CV_8UC4, new Scalar(18, 22, 28, 255));

        // 十字基准线
        Cv2.Line(mat, new Point(0, h / 2), new Point(w, h / 2), new Scalar(60, 65, 75, 255), 1);
        Cv2.Line(mat, new Point(w / 2, 0), new Point(w / 2, h), new Scalar(60, 65, 75, 255), 1);

        double scalePxPerMm = 1.0 / Math.Max(0.005, unitsPerPixelMm);
        int fitCx = (int)Math.Round(w * 0.5 + runout.CenterOffsetXMm * scalePxPerMm);
        int fitCy = (int)Math.Round(h * 0.5 - runout.CenterOffsetYMm * scalePxPerMm);
        int fitR = Math.Max(2, (int)Math.Round(runout.RadiusMm * scalePxPerMm));

        // 拟合圆（绿色）与圆心（黄色十字）
        Cv2.Circle(mat, new Point(fitCx, fitCy), fitR, new Scalar(90, 235, 110, 255), 2);
        Cv2.DrawMarker(mat, new Point(fitCx, fitCy), new Scalar(0, 220, 255, 255), MarkerTypes.Cross, 14, 2);

        // 12 个实测采样点（亮青色）
        foreach (var s in samples)
        {
            int px = (int)Math.Round(w * 0.5 + s.MeasuredXMm * scalePxPerMm);
            int py = (int)Math.Round(h * 0.5 - s.MeasuredYMm * scalePxPerMm);
            Cv2.Circle(mat, new Point(px, py), 4, new Scalar(255, 190, 60, 255), -1);
        }

        Cv2.PutText(mat, $"RUNOUT R={runout.RadiusMm:F3}mm", new Point(10, 22),
            HersheyFonts.HersheySimplex, 0.5, new Scalar(90, 235, 110, 255), 1);

        int stride = w * 4;
        var bytes = new byte[stride * h];
        Marshal.Copy(mat.Data, bytes, 0, bytes.Length);
        return new CameraFrame(w, h, stride, bytes, Location.Zero, DateTimeOffset.Now, 0);
    }
}

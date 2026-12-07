using System.Runtime.InteropServices;
using System.Threading.Channels;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.Vision.Cameras;

/// <summary>
/// 对标原版 OpenPnP ImageCamera：加载高清整台仿真大图（pnp-test.png），
/// 按机台当前 (X, Y) 坐标与 UnitsPerPixelMm 通过 OpenCV WarpAffine 亚像素实时裁剪输出 640x480 视口。
/// </summary>
public sealed class ImageCamera : ICamera
{
    private readonly Func<Location> _locationProvider;
    private readonly int _targetFps;
    private readonly Channel<CameraFrame> _frameChannel;
    private readonly Mat _sourceBgra;
    private readonly object _renderLock = new();
    private CancellationTokenSource? _streamCts;
    private Task? _streamTask;
    private long _frameCounter;
    private int _disposed;

    public string Id { get; }
    public string Name { get; }
    public string ImagePath { get; }
    public int Width { get; }
    public int Height { get; }
    public double UnitsPerPixelMm { get; }
    public Location ImageOffset { get; set; } = Location.Zero;
    public bool IsStreaming => _streamTask is { IsCompleted: false };
    public ChannelReader<CameraFrame> Frames => _frameChannel.Reader;

    public ImageCamera(
        CameraConfig config,
        string imagePath,
        Func<Location> locationProvider)
    {
        if (!File.Exists(imagePath))
        {
            throw new FileNotFoundException($"ImageCamera source image not found: {imagePath}", imagePath);
        }

        ImagePath = imagePath;
        Id = config.Id;
        Name = $"OpenPnP ImageCamera ({Path.GetFileName(imagePath)})";
        Width = Math.Max(160, config.Width);
        Height = Math.Max(120, config.Height);
        UnitsPerPixelMm = config.UnitsPerPixelMm > 0 ? config.UnitsPerPixelMm : 0.04233;
        _targetFps = Math.Clamp(config.TargetFps, 5, 60);
        _locationProvider = locationProvider;

        using var bgr = Cv2.ImRead(imagePath, ImreadModes.Color);
        if (bgr.Empty())
        {
            throw new InvalidDataException($"Failed to decode image file: {imagePath}");
        }

        _sourceBgra = new Mat();
        Cv2.CvtColor(bgr, _sourceBgra, ColorConversionCodes.BGR2BGRA);

        _frameChannel = Channel.CreateBounded<CameraFrame>(new BoundedChannelOptions(1)
        {
            FullMode = BoundedChannelFullMode.DropOldest,
            SingleWriter = true,
            SingleReader = false
        });
    }

    public Task StartStreamingAsync(CancellationToken ct = default)
    {
        if (IsStreaming)
        {
            return Task.CompletedTask;
        }

        _streamCts = CancellationTokenSource.CreateLinkedTokenSource(ct);
        _streamTask = Task.Run(() => StreamLoopAsync(_streamCts.Token));
        return Task.CompletedTask;
    }

    public async Task StopStreamingAsync()
    {
        if (_streamCts is null) return;
        _streamCts.Cancel();
        if (_streamTask is not null)
        {
            try { await _streamTask.ConfigureAwait(false); } catch { }
        }
        _streamCts.Dispose();
        _streamCts = null;
        _streamTask = null;
    }

    public Task<CameraFrame> CaptureSingleAsync(CancellationToken ct = default)
    {
        ct.ThrowIfCancellationRequested();
        return Task.FromResult(RenderFrame(_locationProvider()));
    }

    private async Task StreamLoopAsync(CancellationToken ct)
    {
        using var timer = new PeriodicTimer(TimeSpan.FromMilliseconds(1000.0 / _targetFps));
        try
        {
            _frameChannel.Writer.TryWrite(RenderFrame(_locationProvider()));
            while (await timer.WaitForNextTickAsync(ct).ConfigureAwait(false))
            {
                _frameChannel.Writer.TryWrite(RenderFrame(_locationProvider()));
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private CameraFrame RenderFrame(Location machineLocation)
    {
        lock (_renderLock)
        {
            // 与原版 OpenPnP ImageCamera.java 完全一致的像素投影公式
            var imageLoc = machineLocation.Add(ImageOffset.X, ImageOffset.Y);
            double pixelX = imageLoc.X / UnitsPerPixelMm;
            double pixelY = imageLoc.Y / UnitsPerPixelMm;

            double dx = pixelX - Width * 0.5;
            double dy = _sourceBgra.Height - (pixelY + Height * 0.5);

            using var warpMat = new Mat(2, 3, MatType.CV_64FC1);
            warpMat.Set(0, 0, 1.0);
            warpMat.Set(0, 1, 0.0);
            warpMat.Set(0, 2, -dx);
            warpMat.Set(1, 0, 0.0);
            warpMat.Set(1, 1, 1.0);
            warpMat.Set(1, 2, -dy);

            using var cropped = new Mat(Height, Width, MatType.CV_8UC4);
            Cv2.WarpAffine(
                _sourceBgra,
                cropped,
                warpMat,
                new Size(Width, Height),
                InterpolationFlags.Linear,
                BorderTypes.Constant,
                new Scalar(22, 24, 28, 255));

            int stride = Width * 4;
            var bytes = new byte[stride * Height];
            Marshal.Copy(cropped.Data, bytes, 0, bytes.Length);
            long frameNo = Interlocked.Increment(ref _frameCounter);

            return new CameraFrame(Width, Height, stride, bytes, machineLocation, DateTimeOffset.Now, frameNo);
        }
    }

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        await StopStreamingAsync().ConfigureAwait(false);
        _frameChannel.Writer.TryComplete();
        lock (_renderLock)
        {
            _sourceBgra.Dispose();
        }
    }
}

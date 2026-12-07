using System.Runtime.InteropServices;
using System.Threading.Channels;
using OpenCvSharp;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.Vision.Cameras;

public enum CameraSourceKind
{
    OpenPnPImageCamera,
    Simulated,
    UsbDevice0,
    UsbDevice1
}

/// <summary>
/// 基于 OpenCvSharp4 VideoCapture（DirectShow 优先）的真实 USB 摄像头采集实现。
/// 采用 Bounded Channel (Capacity=1, DropOldest) 防止 UI 渲染延迟积压，每帧严格 using 释放非托管 Mat。
/// </summary>
public sealed class OpenCvUsbCamera : ICamera
{
    private readonly int _deviceIndex;
    private readonly int _requestedWidth;
    private readonly int _requestedHeight;
    private readonly int _targetFps;
    private readonly Func<Location> _locationProvider;
    private readonly Channel<CameraFrame> _frameChannel;
    private CancellationTokenSource? _streamCts;
    private Task? _captureTask;
    private CameraFrame? _latestFrame;
    private long _frameCounter;
    private int _disposed;

    public string Id { get; }
    public string Name { get; }
    public int Width { get; private set; }
    public int Height { get; private set; }
    public double UnitsPerPixelMm { get; }
    public bool IsStreaming => _captureTask is { IsCompleted: false };
    public ChannelReader<CameraFrame> Frames => _frameChannel.Reader;

    public OpenCvUsbCamera(
        CameraConfig config,
        int deviceIndex,
        Func<Location> locationProvider)
    {
        _deviceIndex = Math.Max(0, deviceIndex);
        _requestedWidth = Math.Max(320, config.Width);
        _requestedHeight = Math.Max(240, config.Height);
        _targetFps = Math.Clamp(config.TargetFps, 5, 60);
        _locationProvider = locationProvider;

        Id = $"USB-CAM-{_deviceIndex}";
        Name = $"USB Camera #{_deviceIndex} (OpenCV DirectShow)";
        Width = _requestedWidth;
        Height = _requestedHeight;
        UnitsPerPixelMm = config.UnitsPerPixelMm > 0 ? config.UnitsPerPixelMm : 0.06;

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

        // 先同步探测设备是否可打开，若无物理摄像头直接给出清晰报错
        using (var probe = OpenCapture(_deviceIndex))
        {
            if (!probe.IsOpened())
            {
                throw new InvalidOperationException(
                    $"无法打开 USB 摄像头 #{_deviceIndex}，请检查相机是否已接入或被其他软件占用。");
            }
        }

        _streamCts = CancellationTokenSource.CreateLinkedTokenSource(ct);
        _captureTask = Task.Run(() => CaptureLoopAsync(_streamCts.Token));
        return Task.CompletedTask;
    }

    public async Task StopStreamingAsync()
    {
        if (_streamCts is null) return;
        _streamCts.Cancel();
        if (_captureTask is not null)
        {
            try { await _captureTask.ConfigureAwait(false); } catch { }
        }
        _streamCts.Dispose();
        _streamCts = null;
        _captureTask = null;
    }

    public Task<CameraFrame> CaptureSingleAsync(CancellationToken ct = default)
    {
        if (_latestFrame is not null)
        {
            return Task.FromResult(_latestFrame);
        }

        return Task.Run(() =>
        {
            ct.ThrowIfCancellationRequested();
            using var cap = OpenCapture(_deviceIndex);
            if (!cap.IsOpened())
            {
                throw new InvalidOperationException($"无法打开 USB 摄像头 #{_deviceIndex}。");
            }

            using var bgr = new Mat();
            if (!cap.Read(bgr) || bgr.Empty())
            {
                throw new IOException($"USB 摄像头 #{_deviceIndex} 读取图像帧失败。");
            }

            return ConvertMatToFrame(bgr, _locationProvider());
        }, ct);
    }

    private async Task CaptureLoopAsync(CancellationToken ct)
    {
        using var capture = OpenCapture(_deviceIndex);
        if (!capture.IsOpened())
        {
            return;
        }

        capture.Set(VideoCaptureProperties.FrameWidth, _requestedWidth);
        capture.Set(VideoCaptureProperties.FrameHeight, _requestedHeight);
        capture.Set(VideoCaptureProperties.Fps, _targetFps);

        int delayMs = Math.Max(10, 1000 / _targetFps);
        using var bgr = new Mat();

        try
        {
            while (!ct.IsCancellationRequested)
            {
                if (capture.Read(bgr) && !bgr.Empty())
                {
                    var frame = ConvertMatToFrame(bgr, _locationProvider());
                    _latestFrame = frame;
                    _frameChannel.Writer.TryWrite(frame);
                }

                await Task.Delay(delayMs, ct).ConfigureAwait(false);
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private static VideoCapture OpenCapture(int index)
    {
        var cap = new VideoCapture(index, VideoCaptureAPIs.DSHOW);
        if (!cap.IsOpened())
        {
            cap.Dispose();
            cap = new VideoCapture(index, VideoCaptureAPIs.ANY);
        }
        return cap;
    }

    private CameraFrame ConvertMatToFrame(Mat bgr, Location loc)
    {
        Width = bgr.Width;
        Height = bgr.Height;
        using var bgra = new Mat();
        Cv2.CvtColor(bgr, bgra, ColorConversionCodes.BGR2BGRA);

        int stride = bgra.Width * 4;
        var bytes = new byte[stride * bgra.Height];
        Marshal.Copy(bgra.Data, bytes, 0, bytes.Length);
        long frameNo = Interlocked.Increment(ref _frameCounter);

        return new CameraFrame(bgra.Width, bgra.Height, stride, bytes, loc, DateTimeOffset.Now, frameNo);
    }

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        await StopStreamingAsync().ConfigureAwait(false);
        _frameChannel.Writer.TryComplete();
    }
}

/// <summary>
/// 可在线热切换相机代理：对外保持单一连续的 Frames Channel，内部可随时在仿真顶视相机与真实 USB 摄像头间切换。
/// </summary>
public sealed class SwitchableCamera : ICamera
{
    private readonly CameraConfig _config;
    private readonly Board _board;
    private readonly Func<Location> _locationProvider;
    private readonly string? _resolvedImagePath;
    private readonly SemaphoreSlim _switchLock = new(1, 1);
    private readonly Channel<CameraFrame> _outputChannel;
    private ICamera _inner;
    private CancellationTokenSource? _pumpCts;
    private Task? _pumpTask;
    private int _disposed;

    public CameraSourceKind ActiveSource { get; private set; }
    public string Id => _inner.Id;
    public string Name => _inner.Name;
    public int Width => _inner.Width;
    public int Height => _inner.Height;
    public double UnitsPerPixelMm => _inner.UnitsPerPixelMm;
    public bool IsStreaming => _inner.IsStreaming;
    public ChannelReader<CameraFrame> Frames => _outputChannel.Reader;

    public SwitchableCamera(
        CameraConfig config,
        Board board,
        Func<Location> locationProvider,
        string? imagePath = null)
    {
        _config = config;
        _board = board;
        _locationProvider = locationProvider;
        _resolvedImagePath = ResolveImagePath(imagePath ?? config.SourceImagePath);

        _outputChannel = Channel.CreateBounded<CameraFrame>(new BoundedChannelOptions(1)
        {
            FullMode = BoundedChannelFullMode.DropOldest,
            SingleWriter = false,
            SingleReader = false
        });

        if (_resolvedImagePath is not null)
        {
            _inner = new ImageCamera(config, _resolvedImagePath, locationProvider);
            ActiveSource = CameraSourceKind.OpenPnPImageCamera;
        }
        else
        {
            _inner = new SimulatedTopCamera(config, board, locationProvider);
            ActiveSource = CameraSourceKind.Simulated;
        }
    }

    private static string? ResolveImagePath(string? configuredPath)
    {
        if (string.IsNullOrWhiteSpace(configuredPath)) return null;
        if (File.Exists(configuredPath)) return configuredPath;
        string relativeToBase = Path.Combine(AppContext.BaseDirectory, configuredPath);
        if (File.Exists(relativeToBase)) return relativeToBase;
        return null;
    }

    public async Task SwitchSourceAsync(CameraSourceKind targetSource, CancellationToken ct = default)
    {
        await _switchLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            if (targetSource == ActiveSource && _inner.IsStreaming)
            {
                return;
            }

            ICamera candidate = targetSource switch
            {
                CameraSourceKind.OpenPnPImageCamera when _resolvedImagePath is not null =>
                    new ImageCamera(_config, _resolvedImagePath, _locationProvider),
                CameraSourceKind.OpenPnPImageCamera =>
                    throw new FileNotFoundException("找不到 pnp-test.png 仿真大图资源文件。"),
                CameraSourceKind.UsbDevice0 => new OpenCvUsbCamera(_config, 0, _locationProvider),
                CameraSourceKind.UsbDevice1 => new OpenCvUsbCamera(_config, 1, _locationProvider),
                _ => new SimulatedTopCamera(_config, _board, _locationProvider)
            };

            // 先尝试启动新相机，若 USB 相机不可用则直接抛错并保留当前仿真画面不中断
            try
            {
                await candidate.StartStreamingAsync(ct).ConfigureAwait(false);
            }
            catch
            {
                await candidate.DisposeAsync().ConfigureAwait(false);
                throw;
            }

            await StopPumpAsync().ConfigureAwait(false);
            await _inner.DisposeAsync().ConfigureAwait(false);

            _inner = candidate;
            ActiveSource = targetSource;
            StartPump();
        }
        finally
        {
            _switchLock.Release();
        }
    }

    public async Task StartStreamingAsync(CancellationToken ct = default)
    {
        await _inner.StartStreamingAsync(ct).ConfigureAwait(false);
        StartPump();
    }

    public async Task StopStreamingAsync()
    {
        await StopPumpAsync().ConfigureAwait(false);
        await _inner.StopStreamingAsync().ConfigureAwait(false);
    }

    public Task<CameraFrame> CaptureSingleAsync(CancellationToken ct = default) =>
        _inner.CaptureSingleAsync(ct);

    private void StartPump()
    {
        if (_pumpTask is { IsCompleted: false }) return;
        _pumpCts = new CancellationTokenSource();
        var reader = _inner.Frames;
        var token = _pumpCts.Token;
        _pumpTask = Task.Run(async () =>
        {
            try
            {
                await foreach (var frame in reader.ReadAllAsync(token).ConfigureAwait(false))
                {
                    _outputChannel.Writer.TryWrite(frame);
                }
            }
            catch (OperationCanceledException)
            {
            }
        });
    }

    private async Task StopPumpAsync()
    {
        if (_pumpCts is null) return;
        _pumpCts.Cancel();
        if (_pumpTask is not null)
        {
            try { await _pumpTask.ConfigureAwait(false); } catch { }
        }
        _pumpCts.Dispose();
        _pumpCts = null;
        _pumpTask = null;
    }

    public async ValueTask DisposeAsync()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        await StopPumpAsync().ConfigureAwait(false);
        await _inner.DisposeAsync().ConfigureAwait(false);
        _outputChannel.Writer.TryComplete();
        _switchLock.Dispose();
    }
}

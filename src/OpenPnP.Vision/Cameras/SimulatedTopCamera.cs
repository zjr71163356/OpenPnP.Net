using System.Threading.Channels;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.Vision.Cameras;

/// <summary>
/// 仿真顶视相机：实时按机台当前 X/Y 坐标渲染虚拟 SMT 工作台、PCB 绿油板、金色 Mark 点与 SMD 焊盘。
/// 使用 Bounded Channel (Capacity=1, DropOldest) 保证 UI 永远拿到最新画面，零积压延迟。
/// </summary>
public sealed class SimulatedTopCamera : ICamera
{
    private readonly Func<Location> _locationProvider;
    private readonly Board _board;
    private readonly int _targetFps;
    private readonly Channel<CameraFrame> _frameChannel;
    private CancellationTokenSource? _streamCts;
    private Task? _streamTask;
    private long _frameCounter;
    private int _disposed;

    public string Id { get; }
    public string Name { get; }
    public int Width { get; }
    public int Height { get; }
    public double UnitsPerPixelMm { get; }
    public bool IsStreaming => _streamTask is { IsCompleted: false };
    public ChannelReader<CameraFrame> Frames => _frameChannel.Reader;

    public SimulatedTopCamera(
        CameraConfig config,
        Board demoBoard,
        Func<Location> locationProvider)
    {
        Id = config.Id;
        Name = config.Name;
        Width = Math.Max(160, config.Width);
        Height = Math.Max(120, config.Height);
        UnitsPerPixelMm = config.UnitsPerPixelMm > 0 ? config.UnitsPerPixelMm : 0.06;
        _targetFps = Math.Clamp(config.TargetFps, 5, 60);
        _board = demoBoard;
        _locationProvider = locationProvider;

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
        if (_streamCts is null)
        {
            return;
        }

        _streamCts.Cancel();
        if (_streamTask is not null)
        {
            try
            {
                await _streamTask.ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
            }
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
            // 先立即输出首帧
            _frameChannel.Writer.TryWrite(RenderFrame(_locationProvider()));

            while (await timer.WaitForNextTickAsync(ct).ConfigureAwait(false))
            {
                var frame = RenderFrame(_locationProvider());
                _frameChannel.Writer.TryWrite(frame);
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private CameraFrame RenderFrame(Location machineLoc)
    {
        int w = Width;
        int h = Height;
        int stride = w * 4;
        var pixels = new byte[stride * h];

        double halfW = w * 0.5;
        double halfH = h * 0.5;
        double upp = UnitsPerPixelMm;

        // 计算 PCB 矩形边界（世界坐标 mm）
        double pcbLeft = _board.OriginOffset.X;
        double pcbBottom = _board.OriginOffset.Y;
        double pcbRight = pcbLeft + _board.WidthMm;
        double pcbTop = pcbBottom + _board.HeightMm;

        // 1. 渲染工作台金属底板网格 + 绿色阻焊 PCB
        for (int py = 0; py < h; py++)
        {
            double worldY = machineLoc.Y + (halfH - py) * upp;
            int rowOffset = py * stride;

            bool onGridY = Math.Abs(worldY - Math.Round(worldY / 10.0) * 10.0) < upp * 0.65;
            bool inPcbY = worldY >= pcbBottom && worldY <= pcbTop;
            bool onPcbBorderY = inPcbY && (Math.Abs(worldY - pcbBottom) < 0.8 || Math.Abs(worldY - pcbTop) < 0.8);

            for (int px = 0; px < w; px++)
            {
                double worldX = machineLoc.X + (px - halfW) * upp;
                int idx = rowOffset + px * 4;

                bool inPcb = inPcbY && worldX >= pcbLeft && worldX <= pcbRight;
                if (inPcb)
                {
                    bool onBorder = onPcbBorderY || Math.Abs(worldX - pcbLeft) < 0.8 || Math.Abs(worldX - pcbRight) < 0.8;
                    if (onBorder)
                    {
                        // 丝印白边
                        pixels[idx] = 225; pixels[idx + 1] = 235; pixels[idx + 2] = 225; pixels[idx + 3] = 255;
                    }
                    else
                    {
                        // PCB 深绿阻焊层 + 细微布线网格
                        bool trace = Math.Abs(worldX - Math.Round(worldX / 5.0) * 5.0) < upp * 0.45
                                  || Math.Abs(worldY - Math.Round(worldY / 5.0) * 5.0) < upp * 0.45;
                        pixels[idx] = (byte)(trace ? 42 : 34);     // B
                        pixels[idx + 1] = (byte)(trace ? 98 : 84); // G
                        pixels[idx + 2] = (byte)(trace ? 36 : 26); // R
                        pixels[idx + 3] = 255;
                    }
                }
                else
                {
                    bool onGridX = Math.Abs(worldX - Math.Round(worldX / 10.0) * 10.0) < upp * 0.65;
                    bool grid = onGridX || onGridY;
                    // 铝型材仿真工作台底色
                    pixels[idx] = (byte)(grid ? 60 : 38);     // B
                    pixels[idx + 1] = (byte)(grid ? 56 : 36); // G
                    pixels[idx + 2] = (byte)(grid ? 52 : 34); // R
                    pixels[idx + 3] = 255;
                }
            }
        }

        // 2. 渲染 Fiducial Mark 点与 SMD 元件焊盘
        foreach (var placement in _board.Placements)
        {
            int cx = (int)Math.Round(halfW + (placement.Location.X - machineLoc.X) / upp);
            int cy = (int)Math.Round(halfH - (placement.Location.Y - machineLoc.Y) / upp);

            if (cx < -80 || cx > w + 80 || cy < -80 || cy > h + 80)
            {
                continue;
            }

            if (placement.Type == PlacementType.Fiducial)
            {
                // 外圈阻焊开窗（深绿） + 内圈镀金圆点
                DrawFilledCircle(pixels, w, h, stride, cx, cy, (int)(1.5 / upp), 20, 56, 18);
                DrawFilledCircle(pixels, w, h, stride, cx, cy, (int)(0.65 / upp), 65, 200, 235);
            }
            else if (placement.PartId.Contains("STM32", StringComparison.OrdinalIgnoreCase))
            {
                int halfBox = (int)(3.5 / upp);
                DrawFilledRect(pixels, w, h, stride, cx - halfBox - 5, cy - halfBox - 5, cx + halfBox + 5, cy + halfBox + 5, 175, 195, 210);
                DrawFilledRect(pixels, w, h, stride, cx - halfBox, cy - halfBox, cx + halfBox, cy + halfBox, 38, 38, 42);
                // 1脚白色圆点标记
                DrawFilledCircle(pixels, w, h, stride, cx - halfBox + 10, cy - halfBox + 10, 4, 235, 235, 235);
            }
            else
            {
                // 0603 / 0805 贴片阻容双端银色焊盘 + 黑色/棕色本体
                bool vertical = Math.Abs(Math.Abs(placement.Location.Rotation) - 90) < 45;
                int len = (int)(1.2 / upp);
                int wid = (int)(0.6 / upp);
                int rx = vertical ? wid : len;
                int ry = vertical ? len : wid;

                DrawFilledRect(pixels, w, h, stride, cx - rx, cy - ry, cx + rx, cy + ry, 185, 195, 205);
                DrawFilledRect(pixels, w, h, stride,
                    cx - (vertical ? rx : rx / 2),
                    cy - (vertical ? ry / 2 : ry),
                    cx + (vertical ? rx : rx / 2),
                    cy + (vertical ? ry / 2 : ry),
                    42, 46, 55);
            }
        }

        // 3. 标记坐标原点 (0,0) 红色靶标
        int ox = (int)Math.Round(halfW + (0 - machineLoc.X) / upp);
        int oy = (int)Math.Round(halfH - (0 - machineLoc.Y) / upp);
        if (ox > -20 && ox < w + 20 && oy > -20 && oy < h + 20)
        {
            DrawFilledCircle(pixels, w, h, stride, ox, oy, 8, 50, 60, 220);
        }

        long frameNo = Interlocked.Increment(ref _frameCounter);
        return new CameraFrame(w, h, stride, pixels, machineLoc, DateTimeOffset.Now, frameNo);
    }

    private static void DrawFilledRect(byte[] pixels, int w, int h, int stride, int x0, int y0, int x1, int y1, byte b, byte g, byte r)
    {
        int sx = Math.Clamp(x0, 0, w - 1);
        int ex = Math.Clamp(x1, 0, w - 1);
        int sy = Math.Clamp(y0, 0, h - 1);
        int ey = Math.Clamp(y1, 0, h - 1);

        for (int y = sy; y <= ey; y++)
        {
            int row = y * stride;
            for (int x = sx; x <= ex; x++)
            {
                int idx = row + x * 4;
                pixels[idx] = b;
                pixels[idx + 1] = g;
                pixels[idx + 2] = r;
                pixels[idx + 3] = 255;
            }
        }
    }

    private static void DrawFilledCircle(byte[] pixels, int w, int h, int stride, int cx, int cy, int radius, byte b, byte g, byte r)
    {
        int r2 = radius * radius;
        int sx = Math.Clamp(cx - radius, 0, w - 1);
        int ex = Math.Clamp(cx + radius, 0, w - 1);
        int sy = Math.Clamp(cy - radius, 0, h - 1);
        int ey = Math.Clamp(cy + radius, 0, h - 1);

        for (int y = sy; y <= ey; y++)
        {
            int dy = y - cy;
            int row = y * stride;
            for (int x = sx; x <= ex; x++)
            {
                int dx = x - cx;
                if (dx * dx + dy * dy <= r2)
                {
                    int idx = row + x * 4;
                    pixels[idx] = b;
                    pixels[idx + 1] = g;
                    pixels[idx + 2] = r;
                    pixels[idx + 3] = 255;
                }
            }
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
    }
}

using System.Diagnostics;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using OpenPnP.Core.Spi;

namespace OpenPnP.Wpf.Controls;

public partial class CameraViewport : UserControl
{
    private WriteableBitmap? _bitmap;
    private readonly Stopwatch _fpsWatch = Stopwatch.StartNew();
    private int _framesInSecond;
    private double _currentFps;
    private double _unitsPerPixelMm = 0.06;

    /// <summary>
    /// 当用户点击视口某点时触发，返回该点相对于画面中心的世界坐标偏移量 (dxMm, dyMm)。
    /// </summary>
    public event Action<double, double>? ClickToMoveRequested;

    public CameraViewport()
    {
        InitializeComponent();
    }

    public void UpdateFrame(CameraFrame frame, double unitsPerPixelMm)
    {
        _unitsPerPixelMm = unitsPerPixelMm;

        if (_bitmap is null || _bitmap.PixelWidth != frame.Width || _bitmap.PixelHeight != frame.Height)
        {
            _bitmap = new WriteableBitmap(frame.Width, frame.Height, 96, 96, PixelFormats.Bgra32, null);
            FrameImage.Source = _bitmap;
            ImageContainer.Width = frame.Width;
            ImageContainer.Height = frame.Height;
            FrameImage.Width = frame.Width;
            FrameImage.Height = frame.Height;
        }

        _bitmap.WritePixels(
            new Int32Rect(0, 0, frame.Width, frame.Height),
            frame.BgraPixels,
            frame.Stride,
            0);

        _framesInSecond++;
        if (_fpsWatch.ElapsedMilliseconds >= 500)
        {
            _currentFps = _framesInSecond * 1000.0 / _fpsWatch.ElapsedMilliseconds;
            _framesInSecond = 0;
            _fpsWatch.Restart();
        }

        HudText.Text = $"CAM-TOP | {frame.Width}x{frame.Height} | {_currentFps:F1} FPS | " +
                       $"X:{frame.CapturedAtLocation.X:F2} Y:{frame.CapturedAtLocation.Y:F2} Z:{frame.CapturedAtLocation.Z:F2}";
    }

    private void OnViewportMouseLeftButtonDown(object sender, MouseButtonEventArgs e)
    {
        if (_bitmap is null)
        {
            return;
        }

        Point pos = e.GetPosition(FrameImage);
        if (pos.X < 0 || pos.Y < 0 || pos.X > FrameImage.ActualWidth || pos.Y > FrameImage.ActualHeight)
        {
            return;
        }

        double centerX = FrameImage.ActualWidth * 0.5;
        double centerY = FrameImage.ActualHeight * 0.5;
        double dxMm = (pos.X - centerX) * _unitsPerPixelMm;
        double dyMm = (centerY - pos.Y) * _unitsPerPixelMm; // 屏幕 Y 向下，机台 Y 向上

        ClickToMoveRequested?.Invoke(dxMm, dyMm);
    }
}

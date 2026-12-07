using System.Windows;
using OpenPnP.Wpf.ViewModels;

namespace OpenPnP.Wpf.Views;

public partial class MainWindow : Window
{
    private readonly MainViewModel _viewModel;
    private readonly CancellationTokenSource _renderCts = new();
    private Task? _renderLoopTask;

    public MainWindow(MainViewModel viewModel)
    {
        InitializeComponent();
        _viewModel = viewModel;
        DataContext = viewModel;

        CameraView.ClickToMoveRequested += OnCameraClickToMove;
        Loaded += OnWindowLoaded;
        Closing += OnWindowClosing;
    }

    private async void OnWindowLoaded(object sender, RoutedEventArgs e)
    {
        _renderLoopTask = ConsumeCameraFramesAsync(_renderCts.Token);
        await _viewModel.InitializeAsync();
    }

    private async void OnCameraClickToMove(double dxMm, double dyMm)
    {
        await _viewModel.HandleClickToMoveAsync(dxMm, dyMm);
    }

    private async Task ConsumeCameraFramesAsync(CancellationToken ct)
    {
        try
        {
            var camera = _viewModel.TopCamera;
            await foreach (var frame in camera.Frames.ReadAllAsync(ct))
            {
                await Dispatcher.InvokeAsync(() => CameraView.UpdateFrame(frame, camera.UnitsPerPixelMm));
            }
        }
        catch (OperationCanceledException)
        {
        }
    }

    private void OnWindowClosing(object? sender, System.ComponentModel.CancelEventArgs e)
    {
        _renderCts.Cancel();
        _renderCts.Dispose();
    }
}

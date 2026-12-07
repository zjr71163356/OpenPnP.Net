using System.Windows;
using OpenPnP.JobEngine.Execution;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.Wpf.Views;

namespace OpenPnP.Wpf.Services;

/// <summary>
/// WPF 端异步故障恢复处理器：遇供料器缺料或视觉失败时在 UI 线程弹出非阻塞恢复对话框，
/// 若操作员选择 Retry 且原因为供料器缺料，可自动重置对应供料器余量后继续贴片。
/// </summary>
public sealed class WpfJobErrorHandler : IJobErrorHandler
{
    private readonly FeederRegistry _feeders;

    public WpfJobErrorHandler(FeederRegistry feeders)
    {
        _feeders = feeders;
    }

    public async Task<OperatorRecoveryChoice> HandleErrorAsync(
        string contextMessage,
        Exception exception,
        CancellationToken ct)
    {
        var dispatcher = Application.Current?.Dispatcher;
        if (dispatcher is null)
        {
            return OperatorRecoveryChoice.Abort;
        }

        var choice = await dispatcher.InvokeAsync(() =>
        {
            var dialog = new JobRecoveryDialog(contextMessage, exception.Message);
            if (Application.Current?.MainWindow is { IsVisible: true } owner)
            {
                dialog.Owner = owner;
            }
            dialog.ShowDialog();
            return dialog.Choice;
        }).Task.WaitAsync(ct);

        // 若因缺料触发且操作员点击“补料/重试”，自动补满对应供料器计数
        if (choice == OperatorRecoveryChoice.Retry && exception is FeederEmptyException)
        {
            foreach (var empty in _feeders.Feeders.Where(f => f.RemainingCount == 0))
            {
                empty.Reset();
            }
        }

        return choice;
    }
}

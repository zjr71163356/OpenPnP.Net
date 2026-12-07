using System.Windows;
using OpenPnP.JobEngine.Execution;

namespace OpenPnP.Wpf.Views;

public partial class JobRecoveryDialog : Window
{
    public OperatorRecoveryChoice Choice { get; private set; } = OperatorRecoveryChoice.Abort;

    public JobRecoveryDialog(string contextMessage, string errorDetail)
    {
        InitializeComponent();
        ContextTitleText.Text = contextMessage;
        ErrorDetailText.Text = errorDetail;
    }

    private void OnRetryClick(object sender, RoutedEventArgs e)
    {
        Choice = OperatorRecoveryChoice.Retry;
        DialogResult = true;
    }

    private void OnSkipClick(object sender, RoutedEventArgs e)
    {
        Choice = OperatorRecoveryChoice.Skip;
        DialogResult = true;
    }

    private void OnAbortClick(object sender, RoutedEventArgs e)
    {
        Choice = OperatorRecoveryChoice.Abort;
        DialogResult = false;
    }
}

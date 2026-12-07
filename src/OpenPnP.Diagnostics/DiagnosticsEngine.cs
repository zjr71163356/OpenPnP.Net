using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.JobEngine.Feeders;

namespace OpenPnP.Diagnostics;

public enum IssueSeverity
{
    Info,
    Warning,
    Error
}

public sealed record SolutionAction(
    string Title,
    string Description,
    Func<CancellationToken, Task> ExecuteAsync);

public sealed record MachineIssue(
    string Id,
    string Category,
    IssueSeverity Severity,
    string Title,
    string Description,
    IReadOnlyList<SolutionAction> Solutions);

public sealed record DiagnosticsContext(
    IMachine Machine,
    MachineConfiguration Configuration,
    FeederRegistry Feeders,
    Board ActiveBoard);

public interface IIssueDetector
{
    IEnumerable<MachineIssue> Detect(DiagnosticsContext context);
}

public sealed class MachineReadinessDetector : IIssueDetector
{
    public IEnumerable<MachineIssue> Detect(DiagnosticsContext ctx)
    {
        if (!ctx.Machine.IsEnabled)
        {
            yield return new MachineIssue(
                "MACHINE-DISABLED",
                "Machine",
                IssueSeverity.Warning,
                "机台当前未使能 (Disabled)",
                "运动驱动处于关闭状态，无法执行点动、回零或自动贴片作业。",
                [
                    new SolutionAction(
                        "开启机台使能",
                        "调用 IMachine.SetEnabledAsync(true) 激活驱动使能。",
                        ct => ctx.Machine.SetEnabledAsync(true, ct))
                ]);
        }

        if (ctx.Machine.IsEnabled && !ctx.Machine.IsHomed)
        {
            yield return new MachineIssue(
                "MACHINE-UNHOMED",
                "Motion",
                IssueSeverity.Warning,
                "机台尚未执行机械回零 (Not Homed)",
                "建议在开始正式贴片前先执行全轴回零，确保机械坐标系原点准确。",
                [
                    new SolutionAction(
                        "立即回零 (Home)",
                        "调用 IMachine.HomeAsync() 执行四轴归零。",
                        ct => ctx.Machine.HomeAsync(ct))
                ]);
        }

        if (!ctx.Machine.DefaultHead.DefaultCamera.IsStreaming)
        {
            yield return new MachineIssue(
                "CAMERA-STOPPED",
                "Vision",
                IssueSeverity.Warning,
                "顶视相机未开启视频流",
                "实时视频流未启动，视觉定位与点击居中定位将不可用。",
                [
                    new SolutionAction(
                        "启动顶视相机流",
                        "启动 DefaultCamera 视频采集通道。",
                        ct => ctx.Machine.DefaultHead.DefaultCamera.StartStreamingAsync(ct))
                ]);
        }
    }
}

public sealed class BoardAndFeederDetector : IIssueDetector
{
    public IEnumerable<MachineIssue> Detect(DiagnosticsContext ctx)
    {
        var activePlacements = ctx.ActiveBoard.Placements
            .Where(p => p.Enabled && p.Type == PlacementType.Placement)
            .ToList();

        // 1. 检查 Mark 点数量
        int fidCount = ctx.ActiveBoard.Placements.Count(p => p.Enabled && p.Type == PlacementType.Fiducial);
        if (fidCount < 2)
        {
            yield return new MachineIssue(
                "BOARD-LOW-FIDUCIALS",
                "Vision",
                IssueSeverity.Info,
                $"当前板仅配置了 {fidCount} 个 Mark 点",
                "至少需要 2 个对角 Mark 点才能求解 2D 仿射旋转与缩放纠偏矩阵。",
                []);
        }

        // 2. 检查缺料供料器
        foreach (var feeder in ctx.Feeders.Feeders.Where(f => f.IsEnabled && f.RemainingCount == 0))
        {
            var capturedFeeder = feeder;
            yield return new MachineIssue(
                $"FEEDER-EMPTY-{feeder.Id}",
                "Feeders",
                IssueSeverity.Error,
                $"供料器 {feeder.Name} 已缺料",
                $"物料 {feeder.PartId} 剩余数量为 0，贴片时会触发缺料中断。",
                [
                    new SolutionAction(
                        "重置料位计数 (补料完成)",
                        $"重置供料器 {capturedFeeder.Id} 的 FeedCount 为 0。",
                        _ =>
                        {
                            capturedFeeder.Reset();
                            return Task.CompletedTask;
                        })
                ]);
        }

        // 3. 检查存在未匹配供料器的物料
        var missingParts = activePlacements
            .Select(p => p.PartId)
            .Distinct(StringComparer.OrdinalIgnoreCase)
            .Where(partId => ctx.Feeders.FindFeederForPart(partId) is null)
            .ToList();

        foreach (var partId in missingParts)
        {
            string capturedPart = partId;
            yield return new MachineIssue(
                $"MISSING-FEEDER-{partId}",
                "Feeders",
                IssueSeverity.Error,
                $"物料 {partId} 缺少可用供料器",
                $"当前板有贴片点位需要物料 {partId}，但没有启用且有余料的供料器对应此物料。",
                [
                    new SolutionAction(
                        $"自动添加电动供料器 ({partId})",
                        "在供料器区自动分配一个默认 AutoFeeder 并绑定该物料。",
                        _ =>
                        {
                            int idx = ctx.Configuration.Feeders.Count + 1;
                            var newCfg = new FeederConfig
                            {
                                Id = $"FDR-AUTO-{idx:D2}",
                                Name = $"AutoFeeder #{idx} - {capturedPart}",
                                Kind = FeederKind.Auto,
                                PartId = capturedPart,
                                PickLocation = new Location(20, Math.Min(200, 30 + idx * 18), -10, 0),
                                MaxFeedCount = 100
                            };
                            ctx.Configuration.Feeders.Add(newCfg);
                            return Task.CompletedTask;
                        })
                ]);
        }

        // 4. 检查点位是否超出软限位
        var xAxis = ctx.Configuration.Axes.FirstOrDefault(a => a.Letter.Equals("X", StringComparison.OrdinalIgnoreCase));
        var yAxis = ctx.Configuration.Axes.FirstOrDefault(a => a.Letter.Equals("Y", StringComparison.OrdinalIgnoreCase));
        if (xAxis is not null && yAxis is not null)
        {
            var outOfBounds = activePlacements
                .Where(p => p.Location.X < xAxis.SoftLimitLowMm || p.Location.X > xAxis.SoftLimitHighMm ||
                            p.Location.Y < yAxis.SoftLimitLowMm || p.Location.Y > yAxis.SoftLimitHighMm)
                .ToList();

            if (outOfBounds.Count > 0)
            {
                yield return new MachineIssue(
                    "BOARD-OUT-OF-LIMITS",
                    "Motion",
                    IssueSeverity.Error,
                    $"{outOfBounds.Count} 个点位超出 X/Y 软限位范围",
                    $"例如 {outOfBounds[0].Id} ({outOfBounds[0].Location.X:F1}, {outOfBounds[0].Location.Y:F1}) 超出机台行程 [{xAxis.SoftLimitLowMm}..{xAxis.SoftLimitHighMm}] × [{yAxis.SoftLimitLowMm}..{yAxis.SoftLimitHighMm}]。",
                    []);
            }
        }
    }
}

/// <summary>
/// Issues &amp; Solutions 诊断规则引擎（对标 OpenPnP 2.x Solutions 子系统）。
/// </summary>
public sealed class DiagnosticsEngine
{
    private readonly List<IIssueDetector> _detectors =
    [
        new MachineReadinessDetector(),
        new BoardAndFeederDetector()
    ];

    public IReadOnlyList<MachineIssue> Scan(DiagnosticsContext context) =>
        _detectors
            .SelectMany(d => d.Detect(context))
            .OrderByDescending(i => i.Severity)
            .ToList();
}

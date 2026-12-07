using OpenPnP.Core.Spi;

namespace OpenPnP.Vision.Pipeline;

public sealed record VisionStageResult(string StageName, bool Success, object? Model = null, string? Message = null);

/// <summary>
/// 视觉管线单个处理节点抽象（Phase 2 将无缝接入 OpenCvSharp4 Mat 托管作用域）。
/// </summary>
public interface IVisionStage
{
    string Name { get; }
    bool IsEnabled { get; set; }
    VisionStageResult Process(CameraFrame frame);
}

public sealed class VisionPipeline
{
    private readonly List<IVisionStage> _stages = [];

    public IReadOnlyList<IVisionStage> Stages => _stages;

    public VisionPipeline AddStage(IVisionStage stage)
    {
        _stages.Add(stage);
        return this;
    }

    public IReadOnlyList<VisionStageResult> Execute(CameraFrame frame)
    {
        var results = new List<VisionStageResult>(_stages.Count);
        foreach (var stage in _stages)
        {
            if (!stage.IsEnabled)
            {
                continue;
            }
            results.Add(stage.Process(frame));
        }
        return results;
    }
}

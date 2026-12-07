using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.JobEngine.Planning;
using OpenPnP.Vision.Alignment;

namespace OpenPnP.JobEngine.Execution;

public enum JobExecutionState
{
    Idle,
    Preparing,
    FiducialCheck,
    Planning,
    Picking,
    BottomVisionAlign,
    Placing,
    Paused,
    WaitingForOperator,
    Completed,
    Stopped,
    Faulted
}

public enum OperatorRecoveryChoice
{
    Retry,
    Skip,
    Abort
}

public interface IJobErrorHandler
{
    Task<OperatorRecoveryChoice> HandleErrorAsync(string contextMessage, Exception exception, CancellationToken ct);
}

public sealed class DefaultAbortErrorHandler : IJobErrorHandler
{
    public Task<OperatorRecoveryChoice> HandleErrorAsync(string contextMessage, Exception exception, CancellationToken ct) =>
        Task.FromResult(OperatorRecoveryChoice.Abort);
}

public sealed record JobProgress(
    JobExecutionState State,
    int CompletedCount,
    int TotalCount,
    string? CurrentPlacementId,
    string Message,
    CameraFrame? LatestVisionFrame = null);

/// <summary>
/// 异步贴片作业状态机（对标 OpenPnP ReferencePnpJobProcessor）：
/// 全链路 async/await + CancellationToken，支持暂停、继续、单步调试、Mark点纠偏、底部视觉对中及异步故障恢复。
/// </summary>
public sealed class JobExecutionStateMachine
{
    private readonly IMachine _machine;
    private readonly MachineConfiguration _config;
    private readonly FeederRegistry _feeders;
    private readonly FiducialLocator _fiducialLocator;
    private readonly BottomVisionAligner _bottomVision;
    private readonly TspJobPlanner _planner;
    private readonly IJobErrorHandler _errorHandler;
    private readonly Random _rng = new(42);

    private readonly SemaphoreSlim _pauseGate = new(1, 1);
    private volatile bool _isPaused;
    private volatile bool _singleStepMode;
    private CancellationTokenSource? _jobCts;

    public JobExecutionState State { get; private set; } = JobExecutionState.Idle;
    public BoardTransform LastBoardTransform { get; private set; } = BoardTransform.Identity;

    public event Action<JobProgress>? ProgressChanged;
    public event Action<string>? LogEmitted;

    public JobExecutionStateMachine(
        IMachine machine,
        MachineConfiguration config,
        FeederRegistry feeders,
        FiducialLocator fiducialLocator,
        BottomVisionAligner bottomVision,
        TspJobPlanner? planner = null,
        IJobErrorHandler? errorHandler = null)
    {
        _machine = machine;
        _config = config;
        _feeders = feeders;
        _fiducialLocator = fiducialLocator;
        _bottomVision = bottomVision;
        _planner = planner ?? new TspJobPlanner();
        _errorHandler = errorHandler ?? new DefaultAbortErrorHandler();
    }

    public void Pause()
    {
        if (_isPaused) return;
        _isPaused = true;
        _singleStepMode = false;
        if (_pauseGate.CurrentCount > 0)
        {
            _pauseGate.Wait(0);
        }
        Report(JobExecutionState.Paused, 0, 0, null, "Job paused by operator.");
    }

    public void Resume()
    {
        if (!_isPaused) return;
        _isPaused = false;
        _singleStepMode = false;
        if (_pauseGate.CurrentCount == 0)
        {
            _pauseGate.Release();
        }
        Log("Job resumed.");
    }

    public void StepOnce()
    {
        _singleStepMode = true;
        _isPaused = false;
        if (_pauseGate.CurrentCount == 0)
        {
            _pauseGate.Release();
        }
        Log("Single step triggered.");
    }

    public void Cancel()
    {
        _jobCts?.Cancel();
        if (_pauseGate.CurrentCount == 0)
        {
            _pauseGate.Release();
        }
    }

    public async Task<JobPlanResult> RunBoardAsync(
        Board board,
        double speedFactor = 1.0,
        bool enableFiducials = true,
        bool enableBottomVision = true,
        bool startInSingleStep = false,
        CancellationToken externalCt = default)
    {
        _jobCts?.Dispose();
        _jobCts = CancellationTokenSource.CreateLinkedTokenSource(externalCt);
        var ct = _jobCts.Token;

        _singleStepMode = startInSingleStep;
        _isPaused = false;
        while (_pauseGate.CurrentCount == 0) _pauseGate.Release();

        int completed = 0;
        int total = 0;

        try
        {
            // 1. 准备与校验
            Report(JobExecutionState.Preparing, 0, 0, null, $"Preparing board '{board.Name}'...");
            if (!_machine.IsEnabled)
            {
                await _machine.SetEnabledAsync(true, ct).ConfigureAwait(false);
            }

            foreach (var p in board.Placements.Where(p => p.Enabled && p.Type == PlacementType.Placement))
            {
                p.Status = "Pending";
            }

            // 2. Mark 点视觉定位与 2D 仿射板位纠偏
            LastBoardTransform = BoardTransform.Identity;
            if (enableFiducials && board.Placements.Count(p => p.Enabled && p.Type == PlacementType.Fiducial) >= 2)
            {
                Report(JobExecutionState.FiducialCheck, 0, 0, null, "Running OpenCV fiducial board calibration...");
                var cal = await _fiducialLocator.CalibrateBoardAsync(_machine, board, speedFactor, ct).ConfigureAwait(false);
                LastBoardTransform = cal.Transform;
                foreach (var m in cal.Measurements)
                {
                    Log($"[Fiducial] {m.FiducialId}: nominal={m.NominalLocation}, measured={m.MeasuredLocation}, err={m.ErrorMm:F3}mm");
                    Report(JobExecutionState.FiducialCheck, 0, 0, m.FiducialId,
                        $"Fiducial {m.FiducialId} err={m.ErrorMm:F3}mm", m.DebugFrame);
                }
                Log($"[BoardTransform] {LastBoardTransform}");
            }

            // 3. TSP 路径排程
            Report(JobExecutionState.Planning, 0, 0, null, "Optimizing placement route (TSP 2-opt)...");
            var plan = _planner.Plan(board, _feeders, _machine.CurrentLocation);
            total = plan.Sequence.Count;
            Log($"[Planner] Planned {total} placements. Travel: {plan.OriginalTravelMm:F1}mm -> {plan.OptimizedTravelMm:F1}mm");

            var nozzle = _machine.DefaultHead.DefaultNozzle;

            // 4. 逐点执行：Feed & Pick -> Bottom Vision -> Place
            foreach (var item in plan.Sequence)
            {
                await WaitIfPausedAsync(completed, total, item.Placement.Id, ct).ConfigureAwait(false);

                bool stepDone = false;
                while (!stepDone)
                {
                    ct.ThrowIfCancellationRequested();
                    try
                    {
                        var placement = item.Placement;
                        var feeder = item.Feeder;

                        // (a) 进料并取料（自动应用 NozzleHeadOffsets + Runout + SafeZ + M400）
                        Report(JobExecutionState.Picking, completed, total, placement.Id,
                            $"Feeding {feeder.Name} & picking {placement.PartId}...");
                        await feeder.FeedAsync(nozzle, ct).ConfigureAwait(false);
                        var pickLoc = feeder.PickLocation;
                        await _machine.MoveNozzleToAsync(pickLoc, speedFactor, moveToSafeZFirst: true, ct).ConfigureAwait(false);
                        await nozzle.PickAsync(ct).ConfigureAwait(false);
                        await _machine.MoveNozzleToAsync(pickLoc.Derive(z: _config.Calibration.SafeZMm), speedFactor, moveToSafeZFirst: false, ct).ConfigureAwait(false);
                        placement.Status = "Picked";

                        // (b) 底部视觉对中：真实移动吸嘴至固定下视相机坐标 -> M400 稳像 -> 旋转耦合偏移补偿
                        BottomVisionResult? alignRes = null;
                        double captureAngleDeg = 0.0;
                        if (enableBottomVision)
                        {
                            var bottomCamLoc = _config.Calibration.BottomCameraLocation.Derive(z: _config.Calibration.SafeZMm, rotation: captureAngleDeg);
                            Report(JobExecutionState.BottomVisionAlign, completed, total, placement.Id,
                                $"Moving nozzle to BottomCamera ({bottomCamLoc.X:F1}, {bottomCamLoc.Y:F1}) for {placement.Id}...");

                            await _machine.MoveNozzleToAsync(bottomCamLoc, speedFactor, moveToSafeZFirst: true, ct).ConfigureAwait(false);
                            if (_config.Calibration.CameraSettlingTimeMs > 0)
                            {
                                await Task.Delay(_config.Calibration.CameraSettlingTimeMs, ct).ConfigureAwait(false);
                            }

                            var part = _config.Parts.FirstOrDefault(x => x.Id == placement.PartId);
                            var pkg = _config.Packages.FirstOrDefault(x => x.Id == part?.PackageId)
                                      ?? new Package { Id = "DEFAULT", BodyWidthMm = 2.0, BodyLengthMm = 1.2 };

                            // 仿真吸料微小偏心（±0.25mm, ±4°）交由真实 OpenCV MinAreaRect 算法实测纠偏
                            double simDx = (_rng.NextDouble() - 0.5) * 0.5;
                            double simDy = (_rng.NextDouble() - 0.5) * 0.5;
                            double simAng = (_rng.NextDouble() - 0.5) * 8.0;

                            var bottomFrame = _bottomVision.RenderSimulatedBottomFrame(pkg, simDx, simDy, simAng);
                            alignRes = _bottomVision.AlignFromFrame(bottomFrame);
                            if (!alignRes.Success)
                            {
                                throw new InvalidOperationException($"Bottom vision failed for {placement.Id}: {alignRes.Message}");
                            }

                            placement.Status = "Aligned";
                            Log($"[BottomVision] {placement.Id} @ BottomCam({bottomCamLoc.X:F1},{bottomCamLoc.Y:F1}): {alignRes.Message}");
                            Report(JobExecutionState.BottomVisionAlign, completed, total, placement.Id,
                                alignRes.Message, alignRes.DebugFrame);
                        }

                        // (c) 应用 BoardTransform + 旋转耦合底部对中补偿 + NozzleHeadOffsets/Runout 并贴放
                        var boardCorrected = LastBoardTransform.Apply(placement.Location);
                        var finalPlaceLoc = alignRes is not null
                            ? BottomVisionAligner.ComputeCompensatedPlacementLocation(boardCorrected, alignRes, captureAngleDeg)
                            : boardCorrected;

                        Report(JobExecutionState.Placing, completed, total, placement.Id,
                            $"Placing {placement.Id} at {finalPlaceLoc}...");
                        await _machine.MoveNozzleToAsync(finalPlaceLoc, speedFactor, moveToSafeZFirst: true, ct).ConfigureAwait(false);
                        await nozzle.PlaceAsync(ct).ConfigureAwait(false);
                        await _machine.MoveNozzleToAsync(finalPlaceLoc.Derive(z: _config.Calibration.SafeZMm), speedFactor, moveToSafeZFirst: false, ct).ConfigureAwait(false);

                        placement.Status = "Placed";
                        completed++;
                        stepDone = true;
                        Log($"[Placed] {placement.Id} ({placement.PartId}) [{completed}/{total}]");
                    }
                    catch (OperationCanceledException)
                    {
                        throw;
                    }
                    catch (Exception ex)
                    {
                        Report(JobExecutionState.WaitingForOperator, completed, total, item.Placement.Id,
                            $"Error on {item.Placement.Id}: {ex.Message}");
                        var choice = await _errorHandler.HandleErrorAsync(
                            $"Placement {item.Placement.Id} failed", ex, ct).ConfigureAwait(false);

                        if (choice == OperatorRecoveryChoice.Retry)
                        {
                            Log($"[Recovery] Retrying {item.Placement.Id}...");
                            continue;
                        }
                        if (choice == OperatorRecoveryChoice.Skip)
                        {
                            item.Placement.Status = "Skipped";
                            Log($"[Recovery] Skipped {item.Placement.Id}.");
                            stepDone = true;
                        }
                        else
                        {
                            throw;
                        }
                    }
                }

                if (_singleStepMode && completed < total)
                {
                    Pause();
                }
            }

            Report(JobExecutionState.Completed, completed, total, null, $"Job completed ({completed}/{total} placed).");
            return plan;
        }
        catch (OperationCanceledException)
        {
            Report(JobExecutionState.Stopped, completed, total, null, "Job stopped / cancelled.");
            throw;
        }
        catch (Exception ex)
        {
            Report(JobExecutionState.Faulted, completed, total, null, $"Job faulted: {ex.Message}");
            throw;
        }
    }

    private async Task WaitIfPausedAsync(int completed, int total, string placementId, CancellationToken ct)
    {
        if (!_isPaused) return;
        Report(JobExecutionState.Paused, completed, total, placementId, $"Paused before {placementId}.");
        await _pauseGate.WaitAsync(ct).ConfigureAwait(false);
        _pauseGate.Release();
    }

    private void Report(JobExecutionState state, int completed, int total, string? placementId, string msg, CameraFrame? frame = null)
    {
        State = state;
        ProgressChanged?.Invoke(new JobProgress(state, completed, total, placementId, msg, frame));
    }

    private void Log(string message) => LogEmitted?.Invoke(message);
}

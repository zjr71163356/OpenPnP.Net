using System.Diagnostics;
using Microsoft.CodeAnalysis.CSharp.Scripting;
using Microsoft.CodeAnalysis.Scripting;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.JobEngine.Feeders;

namespace OpenPnP.Scripting;

/// <summary>
/// 暴露给 Roslyn C# 脚本的强类型全局上下文，脚本中可直接调用 Machine / Feeders / MoveTo / Log 等接口。
/// </summary>
public sealed class ScriptGlobals
{
    private readonly Action<string> _logger;
    public IMachine Machine { get; }
    public MachineConfiguration Config { get; }
    public FeederRegistry Feeders { get; }
    public CancellationToken Ct { get; }

    public ScriptGlobals(
        IMachine machine,
        MachineConfiguration config,
        FeederRegistry feeders,
        Action<string> logger,
        CancellationToken ct)
    {
        Machine = machine;
        Config = config;
        Feeders = feeders;
        _logger = logger;
        Ct = ct;
    }

    public void Log(string message) => _logger($"[Script] {message}");

    public Task MoveTo(double x, double y, double z = 0, double c = 0, double speed = 1.5) =>
        Machine.MoveToAsync(new Location(x, y, z, c), speed, Ct);

    public Task Delay(int milliseconds) =>
        Task.Delay(milliseconds, Ct);
}

public sealed record ScriptExecutionResult(
    bool Success,
    object? ReturnValue,
    IReadOnlyList<string> Diagnostics,
    double ElapsedMs,
    string? ErrorMessage = null);

public sealed record ScriptPreset(string Name, string Description, string Code);

/// <summary>
/// 基于 Roslyn 的 C# 动态脚本引擎（对标 OpenPnP Scripting，提供强类型异步执行与事件钩子支持）。
/// </summary>
public sealed class RoslynScriptEngine
{
    private readonly ScriptOptions _options;
    public string ScriptsDirectory { get; }

    public RoslynScriptEngine(string? scriptsDirectory = null)
    {
        ScriptsDirectory = string.IsNullOrWhiteSpace(scriptsDirectory)
            ? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile), ".openpnp-net", "scripts")
            : scriptsDirectory;

        _options = ScriptOptions.Default
            .WithReferences(
                typeof(object).Assembly,
                typeof(Enumerable).Assembly,
                typeof(Location).Assembly,
                typeof(FeederRegistry).Assembly,
                typeof(ScriptGlobals).Assembly)
            .WithImports(
                "System",
                "System.Linq",
                "System.Threading",
                "System.Threading.Tasks",
                "System.Collections.Generic",
                "OpenPnP.Core.Geometry",
                "OpenPnP.Core.Models",
                "OpenPnP.Core.Spi",
                "OpenPnP.JobEngine.Feeders");
    }

    public static IReadOnlyList<ScriptPreset> GetBuiltInPresets() =>
    [
        new ScriptPreset(
            "矩形巡检运动 (Rectangle Tour)",
            "控制机台按演示 PCB 四角顺时针巡检一圈并返回中心",
            """
            // 直接使用全局对象 Machine / Config / Feeders / MoveTo / Log
            Log("开始执行 PCB 四角矩形巡检脚本...");
            var board = Config.DemoBoard;
            double x0 = board.OriginOffset.X;
            double y0 = board.OriginOffset.Y;
            double x1 = x0 + board.WidthMm;
            double y1 = y0 + board.HeightMm;

            await MoveTo(x0, y0, 0, 0, speed: 2.0);
            await MoveTo(x1, y0, 0, 0, speed: 2.0);
            await MoveTo(x1, y1, 0, 0, speed: 2.0);
            await MoveTo(x0, y1, 0, 0, speed: 2.0);
            await MoveTo((x0 + x1) / 2, (y0 + y1) / 2, 0, 0, speed: 2.0);

            Log("矩形巡检完成！");
            return $"Arrived at {Machine.CurrentLocation}";
            """),
        new ScriptPreset(
            "巡检全部供料器余量 (Feeder Report)",
            "遍历 FeederRegistry 输出各供料器绑定物料与剩余数量",
            """
            Log($"当前共注册 {Feeders.Feeders.Count} 个供料器：");
            foreach (var f in Feeders.Feeders)
            {
                Log($" - [{f.Kind}] {f.Name} | Part={f.PartId} | Remaining={f.RemainingCount}/{f.Capacity} | Pick={f.PickLocation}");
            }
            return Feeders.Feeders.Sum(f => f.RemainingCount);
            """),
        new ScriptPreset(
            "一键回零并统计板位 (Home & Stats)",
            "执行全轴回零并统计演示板 Mark 点和贴片元件数量",
            """
            await Machine.HomeAsync(Ct);
            var fidCount = Config.DemoBoard.Placements.Count(p => p.Type == PlacementType.Fiducial);
            var smdCount = Config.DemoBoard.Placements.Count(p => p.Type == PlacementType.Placement);
            Log($"回零完成！当前板 {Config.DemoBoard.Name}: Mark点={fidCount}, 待贴元件={smdCount}");
            return smdCount;
            """)
    ];

    public async Task<ScriptExecutionResult> ExecuteAsync(
        string code,
        ScriptGlobals globals,
        CancellationToken ct = default)
    {
        var sw = Stopwatch.StartNew();
        try
        {
            var script = CSharpScript.Create<object>(code, _options, typeof(ScriptGlobals));
            var diagnostics = script.Compile(ct);
            var errors = diagnostics
                .Where(d => d.Severity == Microsoft.CodeAnalysis.DiagnosticSeverity.Error)
                .Select(d => d.ToString())
                .ToList();

            if (errors.Count > 0)
            {
                sw.Stop();
                return new ScriptExecutionResult(false, null, errors, sw.Elapsed.TotalMilliseconds, errors[0]);
            }

            var state = await script.RunAsync(globals, ct).ConfigureAwait(false);
            sw.Stop();
            return new ScriptExecutionResult(true, state.ReturnValue, [], sw.Elapsed.TotalMilliseconds);
        }
        catch (OperationCanceledException)
        {
            sw.Stop();
            return new ScriptExecutionResult(false, null, [], sw.Elapsed.TotalMilliseconds, "Script execution cancelled.");
        }
        catch (Exception ex)
        {
            sw.Stop();
            return new ScriptExecutionResult(false, null, [ex.ToString()], sw.Elapsed.TotalMilliseconds, ex.Message);
        }
    }

    /// <summary>
    /// 触发指定生命周期事件钩子（如 Startup、Job.Starting、Job.Completed），若存在对应 .csx 文件则自动执行。
    /// </summary>
    public async Task<ScriptExecutionResult?> RunEventHookAsync(
        string eventName,
        ScriptGlobals globals,
        CancellationToken ct = default)
    {
        string path = Path.Combine(ScriptsDirectory, $"{eventName}.csx");
        if (!File.Exists(path))
        {
            return null;
        }

        string code = await File.ReadAllTextAsync(path, ct).ConfigureAwait(false);
        globals.Log($"Running event hook '{eventName}' ({path})...");
        return await ExecuteAsync(code, globals, ct).ConfigureAwait(false);
    }
}

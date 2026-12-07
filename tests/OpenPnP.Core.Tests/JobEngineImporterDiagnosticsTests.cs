using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Diagnostics;
using OpenPnP.Importers;
using OpenPnP.JobEngine.Execution;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.JobEngine.Planning;
using OpenPnP.Motion.Drivers;
using OpenPnP.Motion.Machine;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Cameras;
using Xunit;

namespace OpenPnP.Core.Tests;

public class JobEngineImporterDiagnosticsTests
{
    [Fact]
    public async Task Feeders_StripAndTrayAdvanceCoordinatesAndThrowWhenEmpty()
    {
        var stripCfg = new FeederConfig
        {
            Id = "S1",
            Kind = FeederKind.Strip,
            PartId = "R1",
            PickLocation = new Location(10, 20, -10, 0),
            PartPitchMm = 4.0,
            MaxFeedCount = 2
        };
        var strip = new StripFeeder(stripCfg);

        await strip.FeedAsync(null!);
        Assert.Equal(20.0, strip.PickLocation.Y, precision: 3);
        await strip.FeedAsync(null!);
        Assert.Equal(24.0, strip.PickLocation.Y, precision: 3);
        await Assert.ThrowsAsync<FeederEmptyException>(() => strip.FeedAsync(null!));

        var trayCfg = new FeederConfig
        {
            Id = "T1",
            Kind = FeederKind.Tray,
            PartId = "IC1",
            PickLocation = new Location(100, 50, -9, 0),
            TrayRows = 2,
            TrayColumns = 2,
            TrayPitchXMm = 10,
            TrayPitchYMm = 12
        };
        var tray = new TrayFeeder(trayCfg);
        await tray.FeedAsync(null!); // (0,0)
        await tray.FeedAsync(null!); // (col=1, row=0) -> x=110, y=50
        Assert.Equal(110.0, tray.PickLocation.X, precision: 3);
        await tray.FeedAsync(null!); // (col=0, row=1) -> x=100, y=62
        Assert.Equal(100.0, tray.PickLocation.X, precision: 3);
        Assert.Equal(62.0, tray.PickLocation.Y, precision: 3);
    }

    [Fact]
    public async Task JobExecutionStateMachine_RunsFullBoardEndToEndWithOpenCvVision()
    {
        var config = MachineConfiguration.CreateDefault();
        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);

        var feeders = new FeederRegistry(config.Feeders);
        var fidLocator = new FiducialLocator();
        var bottomVision = new BottomVisionAligner();
        var jobEngine = new JobExecutionStateMachine(machine, config, feeders, fidLocator, bottomVision);

        var plan = await jobEngine.RunBoardAsync(
            config.DemoBoard,
            speedFactor: 4.0,
            enableFiducials: true,
            enableBottomVision: true);

        Assert.Equal(JobExecutionState.Completed, jobEngine.State);
        Assert.Equal(4, plan.Sequence.Count);
        Assert.True(plan.OptimizedTravelMm <= plan.OriginalTravelMm + 1e-3);
        Assert.All(
            config.DemoBoard.Placements.Where(p => p.Type == PlacementType.Placement),
            p => Assert.Equal("Placed", p.Status));
    }

    [Fact]
    public void BoardImporters_ParseKiCadPosAndAltiumCsvAccurately()
    {
        const string kicadSample = """
            ### Module positions
            ## Unit = mm, Angle = deg.
            # Ref    Val      Package           PosX       PosY       Rot     Side
            FID1     MARK     Fiducial:1mm      10.0000    15.0000    0.0     F.Cu
            C1       100n     0603              25.5000    30.2500    90.0    F.Cu
            R1       10k      0603              40.0000    12.5000    180.0   B.Cu
            """;

        var kicadResult = new KiCadPosImporter().ImportFromText(kicadSample);
        Assert.Equal(3, kicadResult.Placements.Count);
        Assert.Equal(PlacementType.Fiducial, kicadResult.Placements[0].Type);
        Assert.Equal(BoardSide.Bottom, kicadResult.Placements[2].Side);

        const string altiumSample = """
            "Designator","Footprint","Mid X","Mid Y","Layer","Rotation","Comment"
            "C1","CAP0603","58.674mm","7.226mm","T","90.00","10uF"
            "R1","RES0603","1000mil","500mil","B","270.00","10kOHM"
            """;

        var altiumResult = new AltiumAndCsvBoardImporter().ImportFromText(altiumSample);
        Assert.Equal(2, altiumResult.Placements.Count);
        Assert.Equal(58.674, altiumResult.Placements[0].Location.X, precision: 3);
        Assert.Equal(25.4, altiumResult.Placements[1].Location.X, precision: 3); // 1000mil == 25.4mm
        Assert.Equal(-90.0, altiumResult.Placements[1].Location.Rotation, precision: 3);
    }

    [Fact]
    public async Task DiagnosticsEngine_DetectsIssuesAndExecutesOneClickSolutions()
    {
        var config = MachineConfiguration.CreateDefault();
        config.Feeders.Clear(); // 故意清空供料器以触发缺失告警

        await using var driver = new SimulationDriver(config);
        await using var camera = new SimulatedTopCamera(config.TopCamera, config.DemoBoard, () => driver.CurrentLocation);
        await using var machine = new ReferenceMachine(config, driver, camera);
        var feeders = new FeederRegistry(config.Feeders);

        var engine = new DiagnosticsEngine();
        var issues = engine.Scan(new DiagnosticsContext(machine, config, feeders, config.DemoBoard));

        var disabledIssue = Assert.Single(issues, i => i.Id == "MACHINE-DISABLED");
        Assert.Contains(issues, i => i.Id.StartsWith("MISSING-FEEDER-"));

        // 执行一键使能修复
        await disabledIssue.Solutions[0].ExecuteAsync(CancellationToken.None);
        Assert.True(machine.IsEnabled);

        // 执行所有缺失供料器的自动修复
        foreach (var missing in issues.Where(i => i.Id.StartsWith("MISSING-FEEDER-")))
        {
            await missing.Solutions[0].ExecuteAsync(CancellationToken.None);
        }
        feeders.SyncWith(config.Feeders);

        var afterIssues = engine.Scan(new DiagnosticsContext(machine, config, feeders, config.DemoBoard));
        Assert.DoesNotContain(afterIssues, i => i.Id == "MACHINE-DISABLED");
        Assert.DoesNotContain(afterIssues, i => i.Id.StartsWith("MISSING-FEEDER-"));
    }
}

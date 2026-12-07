using OpenPnP.Core.Models;

namespace OpenPnP.Core.Models;

public sealed class AxisConfig
{
    public string Id { get; set; } = string.Empty;
    public string Letter { get; set; } = string.Empty;
    public double SoftLimitLowMm { get; set; }
    public double SoftLimitHighMm { get; set; }
    public double HomeCoordinateMm { get; set; }
    public double MaxFeedRateMmPerSec { get; set; } = 120.0;
}

public sealed class CameraConfig
{
    public string Id { get; set; } = "CAM-TOP";
    public string Name { get; set; } = "OpenPnP ImageCamera (pnp-test.png)";
    public string SourceImagePath { get; set; } = "Assets/pnp-test.png";
    public int Width { get; set; } = 640;
    public int Height { get; set; } = 480;
    public double UnitsPerPixelMm { get; set; } = 0.04233;
    public int TargetFps { get; set; } = 30;
}

public sealed class MachineConfiguration
{
    public int ConfigVersion { get; set; } = 0;
    public string MachineName { get; set; } = "OpenPnP.Net Simulation Machine";
    public double DefaultSpeedFactor { get; set; } = 1.0;
    public List<AxisConfig> Axes { get; set; } = [];
    public CameraConfig TopCamera { get; set; } = new();
    public GcodeDriverConfig GcodeDriver { get; set; } = new();
    public AxisTransformConfig AxisTransform { get; set; } = new();
    public CalibrationConfig Calibration { get; set; } = new();
    public List<FeederConfig> Feeders { get; set; } = [];
    public List<Package> Packages { get; set; } = [];
    public List<Part> Parts { get; set; } = [];
    public Board DemoBoard { get; set; } = new();

    public static MachineConfiguration CreateDefault() => new()
    {
        ConfigVersion = 2,
        MachineName = "OpenPnP.Net (pnp-test.png 仿真工作台)",
        DefaultSpeedFactor = 1.0,
        Axes =
        [
            new AxisConfig { Id = "X", Letter = "X", SoftLimitLowMm = 0, SoftLimitHighMm = 300, HomeCoordinateMm = 0, MaxFeedRateMmPerSec = 150 },
            new AxisConfig { Id = "Y", Letter = "Y", SoftLimitLowMm = 0, SoftLimitHighMm = 220, HomeCoordinateMm = 0, MaxFeedRateMmPerSec = 150 },
            new AxisConfig { Id = "Z", Letter = "Z", SoftLimitLowMm = -30, SoftLimitHighMm = 0, HomeCoordinateMm = 0, MaxFeedRateMmPerSec = 60 },
            new AxisConfig { Id = "C", Letter = "C", SoftLimitLowMm = -180, SoftLimitHighMm = 180, HomeCoordinateMm = 0, MaxFeedRateMmPerSec = 360 }
        ],
        TopCamera = new CameraConfig
        {
            Id = "CAM-TOP",
            Name = "OpenPnP ImageCamera (pnp-test.png)",
            SourceImagePath = "Assets/pnp-test.png",
            Width = 640,
            Height = 480,
            UnitsPerPixelMm = 0.04233,
            TargetFps = 30
        },
        GcodeDriver = new GcodeDriverConfig(),
        AxisTransform = new AxisTransformConfig(),
        // 与原版 OpenPnP machine.xml 中 pnp-test.png 纸带供料器位置对齐
        Feeders =
        [
            new FeederConfig
            {
                Id = "F1",
                Name = "Lower Strips - 1 (R0805-1K)",
                Kind = FeederKind.Strip,
                PartId = "R0805-1K",
                PickLocation = new(143.85, 40.28, -10, 0),
                PartPitchMm = -4.0,
                MaxFeedCount = 25
            },
            new FeederConfig
            {
                Id = "F2",
                Name = "Lower Strips - 2 (R0603-1K)",
                Kind = FeederKind.Strip,
                PartId = "R0603-1K",
                PickLocation = new(153.88, 40.20, -10, 0),
                PartPitchMm = -4.0,
                MaxFeedCount = 25
            },
            new FeederConfig
            {
                Id = "F3",
                Name = "Lower Strips - 3 (R0402-1K)",
                Kind = FeederKind.Strip,
                PartId = "R0402-1K",
                PickLocation = new(163.87, 40.26, -10, 0),
                PartPitchMm = -2.0,
                MaxFeedCount = 40
            },
            new FeederConfig
            {
                Id = "F4",
                Name = "Lower Strips - 4 (R0201-1K)",
                Kind = FeederKind.Strip,
                PartId = "R0201-1K",
                PickLocation = new(173.90, 40.26, -10, 0),
                PartPitchMm = -2.0,
                MaxFeedCount = 40
            }
        ],
        Packages =
        [
            new Package { Id = "R0805", Description = "0805 Chip Resistor", BodyWidthMm = 2.0, BodyLengthMm = 1.25, BodyHeightMm = 0.55 },
            new Package { Id = "R0603", Description = "0603 Chip Resistor", BodyWidthMm = 1.6, BodyLengthMm = 0.8, BodyHeightMm = 0.45 },
            new Package { Id = "R0402", Description = "0402 Chip Resistor", BodyWidthMm = 1.0, BodyLengthMm = 0.5, BodyHeightMm = 0.35 },
            new Package { Id = "R0201", Description = "0201 Chip Resistor", BodyWidthMm = 0.6, BodyLengthMm = 0.3, BodyHeightMm = 0.25 },
            new Package { Id = "FIDUCIAL-1X2", Description = "1mm Copper Fiducial", BodyWidthMm = 1.0, BodyLengthMm = 1.0, BodyHeightMm = 0.0 }
        ],
        Parts =
        [
            new Part { Id = "R0805-1K", Name = "0805 1kΩ Resistor", PackageId = "R0805", HeightMm = 0.55 },
            new Part { Id = "R0603-1K", Name = "0603 1kΩ Resistor", PackageId = "R0603", HeightMm = 0.45 },
            new Part { Id = "R0402-1K", Name = "0402 1kΩ Resistor", PackageId = "R0402", HeightMm = 0.35 },
            new Part { Id = "R0201-1K", Name = "0201 1kΩ Resistor", PackageId = "R0201", HeightMm = 0.25 },
            new Part { Id = "FIDUCIAL-1X2", Name = "1mm Fiducial Mark", PackageId = "FIDUCIAL-1X2", HeightMm = 0.0 }
        ],
        // 与原版 OpenPnP samples/pnp-test/pnp-test.job.xml 第一块 Top PCB 像素级对齐 (Origin 3.995, 4.413)
        DemoBoard = new Board
        {
            Id = "PNP-TEST-BOARD-1",
            Name = "pnp-test.board (Board #1 Top)",
            WidthMm = 37.0,
            HeightMm = 28.5,
            OriginOffset = new(3.995, 4.413, 0, 0),
            Placements =
            [
                new Placement { Id = "FID1", PartId = "FIDUCIAL-1X2", Type = PlacementType.Fiducial, Location = new(5.995, 6.413, 0, 0) },
                new Placement { Id = "FID2", PartId = "FIDUCIAL-1X2", Type = PlacementType.Fiducial, Location = new(38.495, 30.913, 0, 0) },
                new Placement { Id = "FID3", PartId = "FIDUCIAL-1X2", Type = PlacementType.Fiducial, Location = new(38.495, 6.413, 0, 0) },
                new Placement { Id = "R1", PartId = "R0805-1K", Type = PlacementType.Placement, Location = new(34.995, 10.413, -12, 0) },
                new Placement { Id = "R10", PartId = "R0603-1K", Type = PlacementType.Placement, Location = new(9.995, 15.413, -12, -90) },
                new Placement { Id = "R6", PartId = "R0402-1K", Type = PlacementType.Placement, Location = new(28.995, 26.413, -12, 45) },
                new Placement { Id = "R8", PartId = "R0201-1K", Type = PlacementType.Placement, Location = new(9.995, 26.413, -12, 0) }
            ]
        }
    };
}

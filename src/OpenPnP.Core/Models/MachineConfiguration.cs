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
    public string Name { get; set; } = "Top Vision Camera (Simulated)";
    public int Width { get; set; } = 640;
    public int Height { get; set; } = 480;
    public double UnitsPerPixelMm { get; set; } = 0.05;
    public int TargetFps { get; set; } = 30;
}

public sealed class MachineConfiguration
{
    public string MachineName { get; set; } = "OpenPnP.Net Simulation Machine";
    public double DefaultSpeedFactor { get; set; } = 1.0;
    public List<AxisConfig> Axes { get; set; } = [];
    public CameraConfig TopCamera { get; set; } = new();
    public GcodeDriverConfig GcodeDriver { get; set; } = new();
    public AxisTransformConfig AxisTransform { get; set; } = new();
    public List<FeederConfig> Feeders { get; set; } = [];
    public List<Package> Packages { get; set; } = [];
    public List<Part> Parts { get; set; } = [];
    public Board DemoBoard { get; set; } = new();

    public static MachineConfiguration CreateDefault() => new()
    {
        MachineName = "OpenPnP.Net Simulation Machine (Phase 1)",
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
            Name = "Top Vision Camera (Simulated)",
            Width = 640,
            Height = 480,
            UnitsPerPixelMm = 0.06,
            TargetFps = 30
        },
        GcodeDriver = new GcodeDriverConfig(),
        Feeders =
        [
            new FeederConfig
            {
                Id = "FDR-STRIP-01",
                Name = "Strip 8mm - 10kΩ 0603",
                Kind = FeederKind.Strip,
                PartId = "R-10K-0603",
                PickLocation = new(18, 40, -10, 0),
                PartPitchMm = 4.0,
                MaxFeedCount = 25
            },
            new FeederConfig
            {
                Id = "FDR-AUTO-01",
                Name = "AutoFeeder #1 - 100nF 0603",
                Kind = FeederKind.Auto,
                PartId = "C-100N-0603",
                PickLocation = new(18, 120, -10, 0),
                MaxFeedCount = 100
            },
            new FeederConfig
            {
                Id = "FDR-AUTO-02",
                Name = "AutoFeeder #2 - 10uF 0805",
                Kind = FeederKind.Auto,
                PartId = "C-10U-0805",
                PickLocation = new(18, 150, -10, 0),
                MaxFeedCount = 100
            },
            new FeederConfig
            {
                Id = "FDR-TRAY-01",
                Name = "IC Matrix Tray - STM32 QFP-32",
                Kind = FeederKind.Tray,
                PartId = "U-STM32",
                PickLocation = new(185, 45, -9, 0),
                TrayRows = 2,
                TrayColumns = 3,
                TrayPitchXMm = 14.0,
                TrayPitchYMm = 14.0
            }
        ],
        Packages =
        [
            new Package { Id = "0603", Description = "0603 Chip Resistor/Capacitor", BodyWidthMm = 1.6, BodyLengthMm = 0.8, BodyHeightMm = 0.45 },
            new Package { Id = "0805", Description = "0805 Chip Capacitor", BodyWidthMm = 2.0, BodyLengthMm = 1.25, BodyHeightMm = 0.8 },
            new Package { Id = "QFP-32", Description = "LQFP-32 MCU", BodyWidthMm = 7.0, BodyLengthMm = 7.0, BodyHeightMm = 1.4 }
        ],
        Parts =
        [
            new Part { Id = "R-10K-0603", Name = "10kΩ 1% Resistor", PackageId = "0603", HeightMm = 0.45 },
            new Part { Id = "C-100N-0603", Name = "100nF X7R Capacitor", PackageId = "0603", HeightMm = 0.45 },
            new Part { Id = "C-10U-0805", Name = "10uF Ceramic Capacitor", PackageId = "0805", HeightMm = 0.8 },
            new Part { Id = "U-STM32", Name = "STM32F103C8 MCU", PackageId = "QFP-32", HeightMm = 1.4 },
            new Part { Id = "FID-1MM", Name = "1mm Copper Fiducial", PackageId = "0603", HeightMm = 0.0 }
        ],
        DemoBoard = new Board
        {
            Id = "PCB-DEMO-01",
            Name = "OpenPnP.Net Demo Board",
            WidthMm = 100.0,
            HeightMm = 70.0,
            OriginOffset = new(50, 40, 0, 0),
            Placements =
            [
                new Placement { Id = "FID1", PartId = "FID-1MM", Type = PlacementType.Fiducial, Location = new(58, 48, 0, 0) },
                new Placement { Id = "FID2", PartId = "FID-1MM", Type = PlacementType.Fiducial, Location = new(142, 102, 0, 0) },
                new Placement { Id = "U1", PartId = "U-STM32", Type = PlacementType.Placement, Location = new(100, 75, -12, 0) },
                new Placement { Id = "R1", PartId = "R-10K-0603", Type = PlacementType.Placement, Location = new(78, 66, -12, 0) },
                new Placement { Id = "R2", PartId = "R-10K-0603", Type = PlacementType.Placement, Location = new(78, 72, -12, 90) },
                new Placement { Id = "C1", PartId = "C-100N-0603", Type = PlacementType.Placement, Location = new(122, 68, -12, 180) },
                new Placement { Id = "C2", PartId = "C-10U-0805", Type = PlacementType.Placement, Location = new(122, 82, -12, -90) }
            ]
        }
    };
}

using OpenPnP.Core.Geometry;

namespace OpenPnP.Core.Models;

public enum BoardSide
{
    Top,
    Bottom
}

public enum PlacementType
{
    Placement,
    Fiducial,
    Ignore
}

public sealed class Package
{
    public string Id { get; set; } = string.Empty;
    public string Description { get; set; } = string.Empty;
    public double BodyWidthMm { get; set; } = 1.6;
    public double BodyLengthMm { get; set; } = 0.8;
    public double BodyHeightMm { get; set; } = 0.5;
}

public sealed class Part
{
    public string Id { get; set; } = string.Empty;
    public string Name { get; set; } = string.Empty;
    public string PackageId { get; set; } = string.Empty;
    public double HeightMm { get; set; } = 0.5;
}

public sealed class Placement
{
    public string Id { get; set; } = string.Empty;
    public string PartId { get; set; } = string.Empty;
    public BoardSide Side { get; set; } = BoardSide.Top;
    public PlacementType Type { get; set; } = PlacementType.Placement;
    public Location Location { get; set; } = Location.Zero;
    public bool Enabled { get; set; } = true;
    public string Status { get; set; } = "Pending";
}

public sealed class Board
{
    public string Id { get; set; } = "DEMO-BOARD";
    public string Name { get; set; } = "OpenPnP Demo PCB";
    public double WidthMm { get; set; } = 100.0;
    public double HeightMm { get; set; } = 70.0;
    public Location OriginOffset { get; set; } = new(40, 30, 0, 0);
    public List<Placement> Placements { get; set; } = [];
}

public sealed class Job
{
    public string Name { get; set; } = "DemoJob";
    public List<Board> Boards { get; set; } = [];
}

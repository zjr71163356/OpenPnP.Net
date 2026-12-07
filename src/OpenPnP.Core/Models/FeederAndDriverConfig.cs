using OpenPnP.Core.Geometry;

namespace OpenPnP.Core.Models;

public enum FeederKind
{
    Strip,
    Auto,
    Tray
}

public sealed class FeederConfig
{
    public string Id { get; set; } = string.Empty;
    public string Name { get; set; } = string.Empty;
    public FeederKind Kind { get; set; } = FeederKind.Strip;
    public string PartId { get; set; } = string.Empty;
    public bool Enabled { get; set; } = true;
    public Location PickLocation { get; set; } = Location.Zero;

    // StripFeeder 参数
    public double PartPitchMm { get; set; } = 4.0;
    public int FeedCount { get; set; }
    public int MaxFeedCount { get; set; } = 20;

    // TrayFeeder 参数
    public int TrayRows { get; set; } = 2;
    public int TrayColumns { get; set; } = 4;
    public double TrayPitchXMm { get; set; } = 12.0;
    public double TrayPitchYMm { get; set; } = 12.0;
}

public sealed class AxisTransformConfig
{
    public double ScaleX { get; set; } = 1.0;
    public double ScaleY { get; set; } = 1.0;
    public double SkewXY { get; set; } = 0.0;
    public double OffsetX { get; set; } = 0.0;
    public double OffsetY { get; set; } = 0.0;
    public double BacklashXMm { get; set; } = 0.0;
    public double BacklashYMm { get; set; } = 0.0;
}

public sealed class GcodeDriverConfig
{
    public string DriverMode { get; set; } = "Simulation"; // Simulation / Loopback / Serial / Tcp
    public string TransportType { get; set; } = "Loopback";
    public string SerialPortName { get; set; } = "COM3";
    public int BaudRate { get; set; } = 115200;
    public string TcpHost { get; set; } = "127.0.0.1";
    public int TcpPort { get; set; } = 23;
    public int CommandTimeoutMs { get; set; } = 5000;
    public string EnableCommand { get; set; } = "M17";
    public string DisableCommand { get; set; } = "M18";
    public string HomeCommand { get; set; } = "G28";
    public string EStopCommand { get; set; } = "M112";
}

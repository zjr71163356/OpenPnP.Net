using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;

namespace OpenPnP.Motion.Axes;

public sealed class ReferenceControllerAxis : IAxis
{
    public string Id { get; }
    public AxisType Type { get; }
    public double Coordinate { get; internal set; }
    public double SoftLimitLow { get; }
    public double SoftLimitHigh { get; }
    public double HomeCoordinate { get; }
    public double MaxFeedRateMmPerSec { get; }

    public ReferenceControllerAxis(AxisConfig config, AxisType type)
    {
        Id = config.Id;
        Type = type;
        SoftLimitLow = config.SoftLimitLowMm;
        SoftLimitHigh = config.SoftLimitHighMm;
        HomeCoordinate = config.HomeCoordinateMm;
        MaxFeedRateMmPerSec = Math.Max(1.0, config.MaxFeedRateMmPerSec);
        Coordinate = HomeCoordinate;
    }

    public bool IsInRange(double value) => value >= SoftLimitLow && value <= SoftLimitHigh;

    public void ValidateCoordinate(double value)
    {
        if (!IsInRange(value))
        {
            throw new ArgumentOutOfRangeException(
                nameof(value),
                value,
                $"Axis {Id} target {value:F3} exceeds soft limits [{SoftLimitLow:F3}, {SoftLimitHigh:F3}].");
        }
    }
}

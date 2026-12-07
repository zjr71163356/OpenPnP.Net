using OpenPnP.Core.Geometry;
using Xunit;

namespace OpenPnP.Core.Tests;

public class GeometryTests
{
    [Fact]
    public void Length_ConvertsBetweenMillimetersAndInchesAccurately()
    {
        var oneInch = new Length(1.0, LengthUnit.Inches);
        var inMm = oneInch.ConvertTo(LengthUnit.Millimeters);
        var backToInch = inMm.ConvertTo(LengthUnit.Inches);

        Assert.Equal(25.4, inMm.Value, precision: 6);
        Assert.Equal(1.0, backToInch.Value, precision: 6);
    }

    [Fact]
    public void Location_NormalizesRotationAndComputes2DDistance()
    {
        var a = new Location(0, 0, 0, 0);
        var b = a.Add(dx: 3, dy: 4, dRotation: 270);

        Assert.Equal(5.0, a.Distance2D(b), precision: 6);
        Assert.Equal(-90.0, b.Rotation, precision: 6);
    }
}

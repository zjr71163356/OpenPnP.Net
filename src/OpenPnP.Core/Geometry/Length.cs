namespace OpenPnP.Core.Geometry;

public enum LengthUnit
{
    Millimeters,
    Centimeters,
    Meters,
    Inches,
    Feet,
    Mils,
    Microns
}

/// <summary>
/// 不可变物理长度值类型，支持不同长度单位之间的精确换算。
/// </summary>
public readonly record struct Length(double Value, LengthUnit Unit = LengthUnit.Millimeters)
{
    public static Length Zero => new(0, LengthUnit.Millimeters);

    public static Length FromMillimeters(double mm) => new(mm, LengthUnit.Millimeters);

    public double ToMillimeters() => Unit switch
    {
        LengthUnit.Millimeters => Value,
        LengthUnit.Centimeters => Value * 10.0,
        LengthUnit.Meters => Value * 1000.0,
        LengthUnit.Inches => Value * 25.4,
        LengthUnit.Feet => Value * 304.8,
        LengthUnit.Mils => Value * 0.0254,
        LengthUnit.Microns => Value * 0.001,
        _ => throw new ArgumentOutOfRangeException(nameof(Unit), Unit, "Unsupported length unit.")
    };

    public Length ConvertTo(LengthUnit targetUnit)
    {
        if (Unit == targetUnit)
        {
            return this;
        }

        double mm = ToMillimeters();
        double converted = targetUnit switch
        {
            LengthUnit.Millimeters => mm,
            LengthUnit.Centimeters => mm / 10.0,
            LengthUnit.Meters => mm / 1000.0,
            LengthUnit.Inches => mm / 25.4,
            LengthUnit.Feet => mm / 304.8,
            LengthUnit.Mils => mm / 0.0254,
            LengthUnit.Microns => mm / 0.001,
            _ => throw new ArgumentOutOfRangeException(nameof(targetUnit), targetUnit, "Unsupported length unit.")
        };

        return new Length(converted, targetUnit);
    }

    public static Length operator +(Length a, Length b) =>
        new(a.Value + b.ConvertTo(a.Unit).Value, a.Unit);

    public static Length operator -(Length a, Length b) =>
        new(a.Value - b.ConvertTo(a.Unit).Value, a.Unit);

    public override string ToString() => $"{Value:F3} {Unit}";
}

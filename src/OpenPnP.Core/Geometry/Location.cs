namespace OpenPnP.Core.Geometry;

/// <summary>
/// 不可变四维空间坐标（X, Y, Z, 旋转角度 Rotation），默认单位毫米与度。
/// </summary>
public readonly record struct Location(
    double X,
    double Y,
    double Z = 0,
    double Rotation = 0,
    LengthUnit Unit = LengthUnit.Millimeters)
{
    public static Location Zero => new(0, 0, 0, 0, LengthUnit.Millimeters);

    public Location ConvertTo(LengthUnit targetUnit)
    {
        if (Unit == targetUnit)
        {
            return this;
        }

        return new Location(
            new Length(X, Unit).ConvertTo(targetUnit).Value,
            new Length(Y, Unit).ConvertTo(targetUnit).Value,
            new Length(Z, Unit).ConvertTo(targetUnit).Value,
            Rotation,
            targetUnit);
    }

    public Location Derive(
        double? x = null,
        double? y = null,
        double? z = null,
        double? rotation = null) =>
        new(x ?? X, y ?? Y, z ?? Z, NormalizeAngle(rotation ?? Rotation), Unit);

    public Location Add(double dx = 0, double dy = 0, double dz = 0, double dRotation = 0) =>
        new(X + dx, Y + dy, Z + dz, NormalizeAngle(Rotation + dRotation), Unit);

    public double Distance2D(Location other)
    {
        var o = other.ConvertTo(Unit);
        double dx = X - o.X;
        double dy = Y - o.Y;
        return Math.Sqrt(dx * dx + dy * dy);
    }

    public static double NormalizeAngle(double angle)
    {
        angle %= 360.0;
        if (angle > 180.0) angle -= 360.0;
        if (angle <= -180.0) angle += 360.0;
        return angle;
    }

    public override string ToString() =>
        $"X:{X:F3} Y:{Y:F3} Z:{Z:F3} C:{Rotation:F2}° ({Unit})";
}

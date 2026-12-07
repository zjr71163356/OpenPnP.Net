namespace OpenPnP.Core.Geometry;

/// <summary>
/// PCB Mark 点标定求得的 2D 相似/仿射校正变换（平移 + 旋转 + 缩放），用于将理论点位映射到真实贴装坐标。
/// </summary>
public readonly record struct BoardTransform(
    double OffsetX,
    double OffsetY,
    double RotationDeg,
    double Scale = 1.0)
{
    public static BoardTransform Identity => new(0, 0, 0, 1.0);

    public Location Apply(Location nominal)
    {
        double rad = RotationDeg * Math.PI / 180.0;
        double cos = Math.Cos(rad) * Scale;
        double sin = Math.Sin(rad) * Scale;

        double x = nominal.X * cos - nominal.Y * sin + OffsetX;
        double y = nominal.X * sin + nominal.Y * cos + OffsetY;
        double rot = Location.NormalizeAngle(nominal.Rotation + RotationDeg);

        return new Location(x, y, nominal.Z, rot, nominal.Unit);
    }

    /// <summary>
    /// 根据两组 Fiducial（理论坐标 vs 实测视觉坐标）求解 2D 相似变换矩阵（平移+旋转+缩放）。
    /// </summary>
    public static BoardTransform SolveFromTwoPoints(
        Location nominal1, Location measured1,
        Location nominal2, Location measured2)
    {
        double ndx = nominal2.X - nominal1.X;
        double ndy = nominal2.Y - nominal1.Y;
        double mdx = measured2.X - measured1.X;
        double mdy = measured2.Y - measured1.Y;

        double nDist = Math.Sqrt(ndx * ndx + ndy * ndy);
        double mDist = Math.Sqrt(mdx * mdx + mdy * mdy);

        if (nDist < 1e-6 || mDist < 1e-6)
        {
            return new BoardTransform(measured1.X - nominal1.X, measured1.Y - nominal1.Y, 0, 1.0);
        }

        double scale = mDist / nDist;
        double nomAngle = Math.Atan2(ndy, ndx);
        double measAngle = Math.Atan2(mdy, mdx);
        double dAngleRad = measAngle - nomAngle;
        double dAngleDeg = Location.NormalizeAngle(dAngleRad * 180.0 / Math.PI);

        double cos = Math.Cos(dAngleRad) * scale;
        double sin = Math.Sin(dAngleRad) * scale;

        double ox = measured1.X - (nominal1.X * cos - nominal1.Y * sin);
        double oy = measured1.Y - (nominal1.X * sin + nominal1.Y * cos);

        return new BoardTransform(ox, oy, dAngleDeg, scale);
    }

    public override string ToString() =>
        $"Offset({OffsetX:F3}, {OffsetY:F3})mm, Rot:{RotationDeg:F3}°, Scale:{Scale:F5}";
}

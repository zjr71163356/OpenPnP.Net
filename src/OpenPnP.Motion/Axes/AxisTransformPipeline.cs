using OpenPnP.Core.Geometry;
using OpenPnP.Core.Spi;

namespace OpenPnP.Motion.Axes;

/// <summary>
/// 坐标变换轴接口：在逻辑坐标与底层物理控制器坐标之间建立可组合的双向数学映射。
/// </summary>
public interface ICoordinateTransform
{
    string Name { get; }
    Location ToRaw(Location logical);
    Location ToLogical(Location raw);
}

/// <summary>
/// 线性非正交与比例误差校正（模拟 OpenPnP ReferenceLinearTransformAxis）：
/// 解决机架 X/Y 导轨不完全垂直（Skew）及步距比例偏差（Scale）。
/// </summary>
public sealed class LinearOrthogonalityTransform : ICoordinateTransform
{
    public string Name => "Linear Orthogonality & Scale Transform";

    public double ScaleX { get; set; } = 1.0;
    public double ScaleY { get; set; } = 1.0;
    public double SkewXY { get; set; } = 0.0; // X 随 Y 产生的非正交剪切系数 (mm/mm)
    public double OffsetX { get; set; } = 0.0;
    public double OffsetY { get; set; } = 0.0;

    public Location ToRaw(Location logical)
    {
        double rawX = logical.X * ScaleX + logical.Y * SkewXY + OffsetX;
        double rawY = logical.Y * ScaleY + OffsetY;
        return logical.Derive(x: rawX, y: rawY);
    }

    public Location ToLogical(Location raw)
    {
        double logicalY = (raw.Y - OffsetY) / (Math.Abs(ScaleY) < 1e-9 ? 1.0 : ScaleY);
        double logicalX = (raw.X - OffsetX - logicalY * SkewXY) / (Math.Abs(ScaleX) < 1e-9 ? 1.0 : ScaleX);
        return raw.Derive(x: logicalX, y: logicalY);
    }
}

/// <summary>
/// 反冲补偿规划器（Directional Overshoot Backlash Compensation）：
/// 当目标移动方向与期望最终趋近方向相反时，先额外过冲 BacklashOffsetMm 再反向回拉消除同步带/丝杠间隙。
/// </summary>
public sealed class BacklashCompensator
{
    public double BacklashXMm { get; set; }
    public double BacklashYMm { get; set; }

    public IReadOnlyList<Location> PlanWaypoints(Location current, Location target)
    {
        bool needX = Math.Abs(BacklashXMm) > 1e-6 && Math.Sign(target.X - current.X) == Math.Sign(BacklashXMm);
        bool needY = Math.Abs(BacklashYMm) > 1e-6 && Math.Sign(target.Y - current.Y) == Math.Sign(BacklashYMm);

        if (!needX && !needY)
        {
            return [target];
        }

        // 先移动到过冲点，再从统一方向回拉到精确目标点
        var overshoot = target.Derive(
            x: needX ? target.X + BacklashXMm : target.X,
            y: needY ? target.Y + BacklashYMm : target.Y);

        return [overshoot, target];
    }
}

/// <summary>
/// 可组合的坐标变换链，将多个变换按顺序串联执行。
/// </summary>
public sealed class AxisTransformPipeline
{
    private readonly List<ICoordinateTransform> _transforms = [];

    public IReadOnlyList<ICoordinateTransform> Transforms => _transforms;

    public AxisTransformPipeline Add(ICoordinateTransform transform)
    {
        _transforms.Add(transform);
        return this;
    }

    public Location ToRaw(Location logical)
    {
        var current = logical;
        for (int i = 0; i < _transforms.Count; i++)
        {
            current = _transforms[i].ToRaw(current);
        }
        return current;
    }

    public Location ToLogical(Location raw)
    {
        var current = raw;
        for (int i = _transforms.Count - 1; i >= 0; i--)
        {
            current = _transforms[i].ToLogical(current);
        }
        return current;
    }
}

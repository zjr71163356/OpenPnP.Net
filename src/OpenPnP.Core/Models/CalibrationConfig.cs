using OpenPnP.Core.Geometry;

namespace OpenPnP.Core.Models;

/// <summary>
/// 吸嘴旋转偏心（Runout）圆拟合标定结果：根据 C 轴角度实时计算吸嘴尖端 XY 偏心量。
/// </summary>
public sealed class NozzleRunoutConfig
{
    public bool IsCalibrated { get; set; }
    public double CenterOffsetXMm { get; set; }
    public double CenterOffsetYMm { get; set; }
    public double RadiusMm { get; set; }
    public double PhaseOffsetDeg { get; set; }
    public double MaxResidualMm { get; set; }

    /// <summary>
    /// 返回吸嘴在指定 C 轴角度下的真实偏心误差向量 (dx, dy)，运动控制时需从目标位置减去此向量。
    /// </summary>
    public (double DxMm, double DyMm) GetOffsetAtAngle(double rotationDeg)
    {
        if (!IsCalibrated)
        {
            return (0, 0);
        }

        double rad = (rotationDeg + PhaseOffsetDeg) * Math.PI / 180.0;
        double dx = CenterOffsetXMm + RadiusMm * Math.Cos(rad);
        double dy = CenterOffsetYMm + RadiusMm * Math.Sin(rad);
        return (dx, dy);
    }
}

/// <summary>
/// 物理标定与双相机配置：集中管理机头偏心（HeadOffsets）、安全高度、固定下视相机坐标及镜头畸变参数。
/// </summary>
public sealed class CalibrationConfig
{
    public double SafeZMm { get; set; } = 0.0;

    /// <summary>
    /// 顶视相机相对机头基准点的安装偏心 (mm)。
    /// </summary>
    public Location TopCameraHeadOffsets { get; set; } = Location.Zero;

    /// <summary>
    /// 吸嘴 N1 相对机头基准点的安装偏心 (mm)，通过压印标定求得。
    /// </summary>
    public Location NozzleHeadOffsets { get; set; } = Location.Zero;

    /// <summary>
    /// 固定下视相机的物理机械坐标（默认对齐原版 OpenPnP machine.xml: 118.8, 7.1）。
    /// </summary>
    public Location BottomCameraLocation { get; set; } = new(118.8, 7.1, 0, 0);
    public double BottomCameraUnitsPerPixelMm { get; set; } = 0.0134375;
    public int CameraSettlingTimeMs { get; set; } = 40;

    /// <summary>
    /// 顶视相机镜头内参 & 5 参数 Brown-Conrady 畸变系数。
    /// </summary>
    public bool LensCalibrationEnabled { get; set; }
    public double Fx { get; set; } = 600.0;
    public double Fy { get; set; } = 600.0;
    public double Cx { get; set; } = 320.0;
    public double Cy { get; set; } = 240.0;
    public double K1 { get; set; }
    public double K2 { get; set; }
    public double P1 { get; set; }
    public double P2 { get; set; }
    public double K3 { get; set; }
    public double CalibrationRmsErrorPx { get; set; }

    public NozzleRunoutConfig NozzleRunout { get; set; } = new();
}

# OpenPnP.Net (Phase 1 C# WPF Prototype)

基于 **.NET 8 + WPF** 重构的 OpenPnP 第一阶段核心原型，实现了**内核无 UI 分层架构**、基于 `Channel<T>` 的仿真异步运动与视觉帧流、JSON 原子配置持久化，以及可交互的深色工业风格桌面端。

## 解决方案结构

```text
OpenPnP.Net.sln
├── src/
│   ├── OpenPnP.Core        # 不可变几何值类型(Length/Location)、领域模型、SPI抽象接口（零UI依赖）
│   ├── OpenPnP.Motion      # Channel<T> 仿真异步驱动、轴软限位、参考机台与急停旁路
│   ├── OpenPnP.Vision      # Bounded Channel (DropOldest) 30FPS 仿真顶视相机与视觉管线底座
│   ├── OpenPnP.Persistence # System.Text.Json 原子配置持久化 (~/.openpnp-net/machine.json)
│   └── OpenPnP.Wpf         # WPF MVVM 桌面端 + WriteableBitmap 相机视口(Click-to-Move)
└── tests/
    └── OpenPnP.Core.Tests  # xUnit 单元测试（几何换算、运动/限位/急停、相机帧流、配置持久化）
```

## 快速构建与运行

```powershell
# 编译整个解决方案
dotnet build OpenPnP.Net.sln

# 运行单元测试
dotnet test OpenPnP.Net.sln

# 启动 WPF 桌面端（无需连接真实贴片机，内置完整仿真 PCB 工作台）
dotnet run --project src/OpenPnP.Wpf/OpenPnP.Wpf.csproj
```

## 原型已验证的核心能力

1. **实时仿真相机视口（`WriteableBitmap` + `Channel<CameraFrame>`）**：30FPS 渲染绿色仿真 PCB、金色 Mark 点、QFP-32 IC 与 0603/0805 阻容焊盘，支持左键点击画面任意点自动居中（Click-to-Move）。
2. **异步运动流水线（`SimulationDriver` + `Channel<MotionCommand>`）**：支持 SmoothStep 加减速插补、四轴软限位校验、速度倍率调节与手动点动（X/Y/Z/C）。
3. **高优先级急停旁路（E-STOP）**：在移动或仿真巡检过程中按下急停，立即取消 `CancellationToken`、清空排队指令、中断运动并关闭吸嘴真空。
4. **仿真贴片巡检（Demo Tour）**：一键遍历演示板上的 Mark 点与所有 SMD 元件点位，演示安全高度移动与 Z 轴取放动作。

# OpenPnP.Net — C# / WPF (.NET 8) SMT Pick and Place Host Software

基于 **.NET 8 + WPF** 重构的开源 SMT 贴片机上位机控制软件（参考 [OpenPnP](https://github.com/openpnp/openpnp) 核心架构），实现内核无 UI 分层解耦、双 `Channel<T>` 异步运动驱动、OpenCvSharp4 视觉对中、TSP 排程作业状态机、EDA 坐标导入与自诊断引导系统。

## 解决方案分层结构

```text
OpenPnP.Net.sln
├── src/
│   ├── OpenPnP.Core         # 不可变几何值类型(Length/Location/BoardTransform)、领域模型、SPI抽象（零UI依赖）
│   ├── OpenPnP.Motion       # 双 Channel<T> GcodeAsyncDriver(串口/TCP/回环)、SimulationDriver、轴变换链(非正交/反冲)
│   ├── OpenPnP.Vision       # OpenCvSharp4 + ResourcesTracker 视觉管线、FiducialLocator、BottomVisionAligner、仿真相机
│   ├── OpenPnP.JobEngine    # 料带/电动/料盘供料器、TSP 2-opt 排程器、支持暂停/单步/故障恢复的异步作业状态机
│   ├── OpenPnP.Importers    # KiCad (.pos) / Altium CSV / 通用 SMT CSV 坐标文件解析器
│   ├── OpenPnP.Diagnostics  # Issues & Solutions 规则巡检与一键自动修复引擎
│   ├── OpenPnP.Scripting    # Roslyn C# 动态脚本引擎（强类型 ScriptGlobals 与生命周期事件钩子）
│   ├── OpenPnP.Persistence  # System.Text.Json 原子写盘配置持久化 (~/.openpnp-net/machine.json)
│   └── OpenPnP.Wpf          # WPF MVVM 桌面宿主 + WriteableBitmap 相机视口(Click-to-Move) + 七大专业工作台标签页
└── tests/
    └── OpenPnP.Core.Tests   # xUnit 单元测试与全流程端到端仿真回归测试
```

## 已完成的核心功能

1. **运动控制与真机协议（`OpenPnP.Motion`）**
   - `GcodeAsyncDriver`：基于双 `Channel<T>`（TX 发送队列 + RX 回包解析）实现异步 G-code 流水线、指令超时检测与 `M112` 高优先级急停直写旁路，支持 `SerialPort`（`BaseStream` 异步读写）、`TCP Socket` 与内存回环三种传输。
   - 轴变换链：`LinearOrthogonalityTransform`（非正交剪切与比例误差双向校正）+ `BacklashCompensator`（定向过冲反冲补偿路径拆解）。
   - `SimulationDriver`：SmoothStep 加减速插补仿真、四轴软限位保护与急停瞬间取消。
2. **机器视觉与对中（`OpenPnP.Vision`）**
   - 基于 `OpenCvSharp4` + `ResourcesTracker` 的确定性非托管内存作用域（`VisionPipelineContext`），避免 OpenCV `Mat` 泄漏。
   - 内置灰度、高斯模糊、阈值、形态学、Canny、Mark 点亚像素圆心检测（`DetectFiducialCircleStage`）、元件旋转矩形对中（`FindComponentMinAreaRectStage`）与彩色叠加渲染节点。
   - `FiducialLocator`（双 Mark 点求解 2D 仿射平移/旋转/缩放矩阵）与 `BottomVisionAligner`（底部视觉偏心与角度误差补偿）。
3. **全自动贴片作业引擎（`OpenPnP.JobEngine`）**
   - 内置 `StripFeeder`（料带步进）、`AutoFeeder`（电动进料）、`TrayFeeder`（矩阵料盘）三种供料器。
   - `TspJobPlanner`（最近邻 + 2-opt 局部搜索）优化取放总行程。
   - `JobExecutionStateMachine` 全链路 `async/await` 状态机，支持 **启动 / 暂停 / 继续 / 单步调试 / 停止 / 异步故障恢复**。
4. **EDA 导入与自诊断（`OpenPnP.Importers` + `OpenPnP.Diagnostics`）**
   - 支持直接导入 **KiCad `.pos`**、**Altium CSV**（自动换算 `mm / mil / in`）及通用 CSV。
   - `DiagnosticsEngine` 自动扫描未使能、未回零、缺料/缺失供料器、超软限位点位等问题，并提供一键执行修复动作。

## 构建、测试与启动

```powershell
# 编译整个解决方案
dotnet build OpenPnP.Net.sln

# 运行全部单元测试与端到端仿真测试
dotnet test OpenPnP.Net.sln

# 启动 WPF 桌面端（内置仿真工作台，无需真实硬件即可体验完整贴片流程）
dotnet run --project src/OpenPnP.Wpf/OpenPnP.Wpf.csproj
```

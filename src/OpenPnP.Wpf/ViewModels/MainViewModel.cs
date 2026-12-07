using System.Collections.ObjectModel;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using Microsoft.Win32;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Diagnostics;
using OpenPnP.Importers;
using OpenPnP.JobEngine.Execution;
using OpenPnP.JobEngine.Feeders;
using OpenPnP.JobEngine.Planning;
using OpenPnP.Motion.Drivers;
using OpenPnP.Persistence;
using OpenPnP.Scripting;
using OpenPnP.Vision.Alignment;
using OpenPnP.Vision.Calibration;
using OpenPnP.Vision.Cameras;
using OpenPnP.Vision.Pipeline;
using OpenPnP.Wpf.Mvvm;

namespace OpenPnP.Wpf.ViewModels;

public sealed record LogEntry(string Timestamp, string Message);

public sealed record FeederRowView(
    string Id,
    string Name,
    FeederKind Kind,
    string PartId,
    string PickLocationText,
    int FeedCount,
    int Capacity,
    int RemainingCount,
    IManagedFeeder Source);

public sealed record DiagnosticIssueView(
    string Id,
    string Category,
    IssueSeverity Severity,
    string Title,
    string Description,
    string SolutionTitle,
    MachineIssue Source);

/// <summary>
/// 视觉管线单个 Stage 的可交互视图项：支持实时勾选启停并绑定该步的中间处理预览图。
/// </summary>
public sealed class VisionStageItemView : ObservableObject
{
    private readonly Action _onToggled;
    private bool _isEnabled;
    private bool _success;
    private double _elapsedMs;
    private string _message = string.Empty;
    private CameraFrame? _previewSnapshot;

    public IVisionStage Stage { get; }
    public string StageName => Stage.Name;

    public bool IsEnabled
    {
        get => _isEnabled;
        set
        {
            if (SetProperty(ref _isEnabled, value))
            {
                Stage.IsEnabled = value;
                _onToggled();
            }
        }
    }

    public bool Success { get => _success; set => SetProperty(ref _success, value); }
    public double ElapsedMs { get => _elapsedMs; set => SetProperty(ref _elapsedMs, value); }
    public string Message { get => _message; set => SetProperty(ref _message, value); }
    public CameraFrame? PreviewSnapshot { get => _previewSnapshot; set => SetProperty(ref _previewSnapshot, value); }

    public VisionStageItemView(IVisionStage stage, Action onToggled)
    {
        Stage = stage;
        _isEnabled = stage.IsEnabled;
        _onToggled = onToggled;
    }
}

public sealed class MainViewModel : ObservableObject
{
    private readonly IMachine _machine;
    private readonly SwitchableDriver _switchableDriver;
    private readonly SwitchableCamera _switchableCamera;
    private readonly IConfigurationStore _configStore;
    private readonly MachineConfiguration _configuration;
    private readonly FeederRegistry _feederRegistry;
    private readonly FiducialLocator _fiducialLocator;
    private readonly BottomVisionAligner _bottomVision;
    private readonly TspJobPlanner _tspPlanner;
    private readonly JobExecutionStateMachine _jobEngine;
    private readonly BoardImportService _importService;
    private readonly DiagnosticsEngine _diagnosticsEngine;
    private readonly RoslynScriptEngine _scriptEngine;
    private readonly PhysicalCalibrationService _calibrationService;

    private Location _currentLocation;
    private MachineState _machineState;
    private JobExecutionState _jobState = JobExecutionState.Idle;
    private bool _isEnabled;
    private bool _isHomed;
    private bool _isVacuumOn;
    private double _jogStepMm = 5.0;
    private double _jogAngleDeg = 15.0;
    private double _speedFactor = 1.5;
    private int _jobCompletedCount;
    private int _jobTotalCount;
    private string _boardTransformText = "BoardTransform: Identity (Not Calibrated)";
    private Placement? _selectedPlacement;
    private FeederRowView? _selectedFeeder;
    private DiagnosticIssueView? _selectedIssue;

    // 相机热切换
    private CameraSourceKind _selectedCameraSource = CameraSourceKind.OpenPnPImageCamera;
    private string _activeCameraText = "OpenPnP ImageCamera (pnp-test.png)";

    // 驱动热切换 & G-code 控制台 & 轴变换链
    private DriverMode _selectedDriverMode;
    private string _activeDriverText;
    private string _selectedSerialPort;
    private int _serialBaudRate;
    private string _tcpHost;
    private int _tcpPort;
    private string _gcodeInputLine = "M115";
    private double _scaleX;
    private double _scaleY;
    private double _skewXY;
    private double _backlashXMm;
    private double _backlashYMm;

    // OpenCV 交互式逐 Stage 调试器
    private string _activeVisionPipelineMode = "Fiducial";
    private CameraFrame? _lastVisionSourceFrame;
    private VisionStageItemView? _selectedVisionStage;
    private BitmapSource? _visionPreviewImage;
    private string _visionSummaryText = "先点击捕获 Mark 点或底部仿真图，再勾选 Stage / 拖动参数滑块实时预览任意中间步骤";
    private int _visionBlurKernel = 5;
    private double _visionThresholdValue = 165;
    private bool _visionUseOtsu;
    private int _visionMorphKernel = 3;
    private bool _suppressVisionReRun;

    // Roslyn 脚本引擎
    private ScriptPreset? _selectedScriptPreset;
    private string _scriptCode = string.Empty;
    private string _scriptOutput = "点击「▶ 运行脚本」实时编译执行上方 C# 代码（支持 Machine / Feeders / MoveTo / Log）";
    private bool _isScriptRunning;
    private CancellationTokenSource? _scriptCts;

    // 物理标定闭环 UI 状态
    private double _calNozzleOffsetX;
    private double _calNozzleOffsetY;
    private double _calBottomCamX;
    private double _calBottomCamY;
    private double _calSafeZMm;
    private Location? _recordedStampLoc;
    private Location? _recordedCamCenterLoc;
    private string _calibrationSummary = "支持：像素当量双步标定 / 吸嘴偏心 HeadOffset / 12角度 Runout 圆拟合 / 棋盘格畸变标定";
    private BitmapSource? _calibrationPreviewImage;

    private string _statusMessage = "Ready (Simulation Mode)";

    public string WindowTitle => $"{_configuration.MachineName} — OpenPnP.Net";
    public string ConfigPath => _configStore.ConfigFilePath;
    public ICamera TopCamera => _switchableCamera;

    public ObservableCollection<Placement> Placements { get; }
    public ObservableCollection<FeederRowView> Feeders { get; } = [];
    public ObservableCollection<VisionStageItemView> VisionStages { get; } = [];
    public ObservableCollection<DiagnosticIssueView> DiagnosticIssues { get; } = [];
    public ObservableCollection<string> GcodeTerminalLines { get; } = [];
    public ObservableCollection<string> SerialPorts { get; } = [];
    public ObservableCollection<LogEntry> Logs { get; } = [];

    public double[] JogStepOptions { get; } = [0.1, 1.0, 5.0, 10.0, 25.0];
    public CameraSourceKind[] CameraSourceOptions { get; } = [CameraSourceKind.OpenPnPImageCamera, CameraSourceKind.Simulated, CameraSourceKind.UsbDevice0, CameraSourceKind.UsbDevice1];
    public DriverMode[] DriverModeOptions { get; } = [DriverMode.Simulation, DriverMode.GcodeLoopback, DriverMode.GcodeSerial, DriverMode.GcodeTcp];
    public int[] BaudRateOptions { get; } = [9600, 57600, 115200, 250000];
    public IReadOnlyList<ScriptPreset> ScriptPresets { get; }

    public Location CurrentLocation
    {
        get => _currentLocation;
        private set
        {
            if (SetProperty(ref _currentLocation, value))
            {
                OnPropertyChanged(nameof(XText));
                OnPropertyChanged(nameof(YText));
                OnPropertyChanged(nameof(ZText));
                OnPropertyChanged(nameof(CText));
            }
        }
    }

    public string XText => $"{CurrentLocation.X:F3} mm";
    public string YText => $"{CurrentLocation.Y:F3} mm";
    public string ZText => $"{CurrentLocation.Z:F3} mm";
    public string CText => $"{CurrentLocation.Rotation:F2} °";

    public MachineState MachineState
    {
        get => _machineState;
        private set
        {
            if (SetProperty(ref _machineState, value))
            {
                OnPropertyChanged(nameof(StateText));
                RefreshCommandStates();
            }
        }
    }

    public string StateText => MachineState.ToString().ToUpperInvariant();

    public JobExecutionState JobState
    {
        get => _jobState;
        private set
        {
            if (SetProperty(ref _jobState, value))
            {
                OnPropertyChanged(nameof(JobStateText));
                OnPropertyChanged(nameof(IsJobRunning));
                OnPropertyChanged(nameof(PauseResumeButtonText));
                RefreshCommandStates();
            }
        }
    }

    public string JobStateText => $"JOB: {JobState.ToString().ToUpperInvariant()}";
    public bool IsJobRunning => JobState is not (JobExecutionState.Idle or JobExecutionState.Completed or JobExecutionState.Stopped or JobExecutionState.Faulted);
    public string PauseResumeButtonText => JobState == JobExecutionState.Paused ? "继续 (Resume)" : "暂停 (Pause)";

    public int JobCompletedCount
    {
        get => _jobCompletedCount;
        private set
        {
            if (SetProperty(ref _jobCompletedCount, value))
            {
                OnPropertyChanged(nameof(JobProgressPercent));
                OnPropertyChanged(nameof(JobProgressText));
            }
        }
    }

    public int JobTotalCount
    {
        get => _jobTotalCount;
        private set
        {
            if (SetProperty(ref _jobTotalCount, value))
            {
                OnPropertyChanged(nameof(JobProgressPercent));
                OnPropertyChanged(nameof(JobProgressText));
            }
        }
    }

    public double JobProgressPercent => JobTotalCount > 0 ? 100.0 * JobCompletedCount / JobTotalCount : 0;
    public string JobProgressText => $"{JobCompletedCount} / {JobTotalCount} ({JobProgressPercent:F0}%)";

    public string BoardTransformText { get => _boardTransformText; private set => SetProperty(ref _boardTransformText, value); }

    public bool IsEnabled
    {
        get => _isEnabled;
        private set
        {
            if (SetProperty(ref _isEnabled, value))
            {
                OnPropertyChanged(nameof(EnableButtonText));
                RefreshCommandStates();
            }
        }
    }

    public string EnableButtonText => IsEnabled ? "关闭使能 (Disable)" : "开启使能 (Enable)";
    public bool IsHomed { get => _isHomed; private set => SetProperty(ref _isHomed, value); }

    public bool IsVacuumOn
    {
        get => _isVacuumOn;
        private set
        {
            if (SetProperty(ref _isVacuumOn, value))
            {
                OnPropertyChanged(nameof(VacuumButtonText));
            }
        }
    }

    public string VacuumButtonText => IsVacuumOn ? "吸嘴真空：ON" : "吸嘴真空：OFF";
    public double JogStepMm { get => _jogStepMm; set => SetProperty(ref _jogStepMm, value); }
    public double JogAngleDeg { get => _jogAngleDeg; set => SetProperty(ref _jogAngleDeg, value); }
    public double SpeedFactor { get => _speedFactor; set => SetProperty(ref _speedFactor, Math.Clamp(value, 0.2, 3.0)); }

    public CameraSourceKind SelectedCameraSource { get => _selectedCameraSource; set => SetProperty(ref _selectedCameraSource, value); }
    public string ActiveCameraText { get => _activeCameraText; private set => SetProperty(ref _activeCameraText, value); }

    public DriverMode SelectedDriverMode { get => _selectedDriverMode; set => SetProperty(ref _selectedDriverMode, value); }
    public string ActiveDriverText { get => _activeDriverText; private set => SetProperty(ref _activeDriverText, value); }
    public string SelectedSerialPort { get => _selectedSerialPort; set => SetProperty(ref _selectedSerialPort, value); }
    public int SerialBaudRate { get => _serialBaudRate; set => SetProperty(ref _serialBaudRate, value); }
    public string TcpHost { get => _tcpHost; set => SetProperty(ref _tcpHost, value); }
    public int TcpPort { get => _tcpPort; set => SetProperty(ref _tcpPort, value); }
    public string GcodeInputLine { get => _gcodeInputLine; set => SetProperty(ref _gcodeInputLine, value); }

    public double ScaleX { get => _scaleX; set => SetProperty(ref _scaleX, value); }
    public double ScaleY { get => _scaleY; set => SetProperty(ref _scaleY, value); }
    public double SkewXY { get => _skewXY; set => SetProperty(ref _skewXY, value); }
    public double BacklashXMm { get => _backlashXMm; set => SetProperty(ref _backlashXMm, value); }
    public double BacklashYMm { get => _backlashYMm; set => SetProperty(ref _backlashYMm, value); }

    public Placement? SelectedPlacement
    {
        get => _selectedPlacement;
        set
        {
            if (SetProperty(ref _selectedPlacement, value))
            {
                MoveToSelectedPlacementCommand?.NotifyCanExecuteChanged();
            }
        }
    }

    public FeederRowView? SelectedFeeder
    {
        get => _selectedFeeder;
        set
        {
            if (SetProperty(ref _selectedFeeder, value))
            {
                FeedSelectedFeederCommand?.NotifyCanExecuteChanged();
                MoveToSelectedFeederCommand?.NotifyCanExecuteChanged();
                DepleteSelectedFeederCommand?.NotifyCanExecuteChanged();
            }
        }
    }

    public DiagnosticIssueView? SelectedIssue
    {
        get => _selectedIssue;
        set
        {
            if (SetProperty(ref _selectedIssue, value))
            {
                FixSelectedIssueCommand?.NotifyCanExecuteChanged();
            }
        }
    }

    public VisionStageItemView? SelectedVisionStage
    {
        get => _selectedVisionStage;
        set
        {
            if (SetProperty(ref _selectedVisionStage, value) && value?.PreviewSnapshot is not null)
            {
                VisionPreviewImage = CreateBitmapSource(value.PreviewSnapshot);
                VisionSummaryText = $"[Stage 预览] {value.StageName} ({value.ElapsedMs:F2}ms): {value.Message}";
            }
        }
    }

    public int VisionBlurKernel
    {
        get => _visionBlurKernel;
        set
        {
            int odd = Math.Clamp(value | 1, 3, 15);
            if (SetProperty(ref _visionBlurKernel, odd))
            {
                ApplyVisionParamsAndReRun();
            }
        }
    }

    public double VisionThresholdValue
    {
        get => _visionThresholdValue;
        set
        {
            if (SetProperty(ref _visionThresholdValue, Math.Clamp(value, 10, 250)))
            {
                ApplyVisionParamsAndReRun();
            }
        }
    }

    public bool VisionUseOtsu
    {
        get => _visionUseOtsu;
        set
        {
            if (SetProperty(ref _visionUseOtsu, value))
            {
                ApplyVisionParamsAndReRun();
            }
        }
    }

    public int VisionMorphKernel
    {
        get => _visionMorphKernel;
        set
        {
            int odd = Math.Clamp(value | 1, 3, 11);
            if (SetProperty(ref _visionMorphKernel, odd))
            {
                ApplyVisionParamsAndReRun();
            }
        }
    }

    public BitmapSource? VisionPreviewImage { get => _visionPreviewImage; private set => SetProperty(ref _visionPreviewImage, value); }
    public string VisionSummaryText { get => _visionSummaryText; private set => SetProperty(ref _visionSummaryText, value); }

    public ScriptPreset? SelectedScriptPreset
    {
        get => _selectedScriptPreset;
        set
        {
            if (SetProperty(ref _selectedScriptPreset, value) && value is not null)
            {
                ScriptCode = value.Code;
            }
        }
    }

    public string ScriptCode { get => _scriptCode; set => SetProperty(ref _scriptCode, value); }
    public string ScriptOutput { get => _scriptOutput; private set => SetProperty(ref _scriptOutput, value); }

    public bool IsScriptRunning
    {
        get => _isScriptRunning;
        private set
        {
            if (SetProperty(ref _isScriptRunning, value))
            {
                RunScriptCommand?.NotifyCanExecuteChanged();
                CancelScriptCommand?.NotifyCanExecuteChanged();
            }
        }
    }

    public string StatusMessage { get => _statusMessage; private set => SetProperty(ref _statusMessage, value); }

    public double CalNozzleOffsetX { get => _calNozzleOffsetX; set => SetProperty(ref _calNozzleOffsetX, value); }
    public double CalNozzleOffsetY { get => _calNozzleOffsetY; set => SetProperty(ref _calNozzleOffsetY, value); }
    public double CalBottomCamX { get => _calBottomCamX; set => SetProperty(ref _calBottomCamX, value); }
    public double CalBottomCamY { get => _calBottomCamY; set => SetProperty(ref _calBottomCamY, value); }
    public double CalSafeZMm { get => _calSafeZMm; set => SetProperty(ref _calSafeZMm, value); }
    public string CalibrationSummary { get => _calibrationSummary; private set => SetProperty(ref _calibrationSummary, value); }
    public BitmapSource? CalibrationPreviewImage { get => _calibrationPreviewImage; private set => SetProperty(ref _calibrationPreviewImage, value); }
    public string RunoutStatusText => _configuration.Calibration.NozzleRunout.IsCalibrated
        ? $"Runout 已标定: Center=({_configuration.Calibration.NozzleRunout.CenterOffsetXMm:F3}, {_configuration.Calibration.NozzleRunout.CenterOffsetYMm:F3})mm, R={_configuration.Calibration.NozzleRunout.RadiusMm:F3}mm, MaxErr={_configuration.Calibration.NozzleRunout.MaxResidualMm:F4}mm"
        : "Runout 尚未标定（点击右侧按钮运行 12 角度 360° 最小二乘圆拟合）";

    public AsyncRelayCommand ToggleEnableCommand { get; }
    public AsyncRelayCommand HomeCommand { get; }
    public AsyncRelayCommand EmergencyStopCommand { get; }
    public AsyncRelayCommand ToggleVacuumCommand { get; }
    public AsyncRelayCommand JogXPlusCommand { get; }
    public AsyncRelayCommand JogXMinusCommand { get; }
    public AsyncRelayCommand JogYPlusCommand { get; }
    public AsyncRelayCommand JogYMinusCommand { get; }
    public AsyncRelayCommand JogZPlusCommand { get; }
    public AsyncRelayCommand JogZMinusCommand { get; }
    public AsyncRelayCommand JogCPlusCommand { get; }
    public AsyncRelayCommand JogCMinusCommand { get; }
    public AsyncRelayCommand MoveToSelectedPlacementCommand { get; }
    public AsyncRelayCommand StartJobCommand { get; }
    public RelayCommand PauseResumeJobCommand { get; }
    public RelayCommand StepJobCommand { get; }
    public RelayCommand StopJobCommand { get; }
    public RelayCommand OptimizeTspCommand { get; }
    public RelayCommand ImportEdaFileCommand { get; }
    public AsyncRelayCommand TestFiducialVisionCommand { get; }
    public AsyncRelayCommand TestBottomVisionCommand { get; }
    public AsyncRelayCommand SwitchCameraSourceCommand { get; }
    public AsyncRelayCommand SwitchDriverCommand { get; }
    public RelayCommand RefreshPortsCommand { get; }
    public RelayCommand ApplyAxisTransformCommand { get; }
    public AsyncRelayCommand SendGcodeCommand { get; }
    public RelayCommand ClearGcodeTerminalCommand { get; }
    public AsyncRelayCommand RunScriptCommand { get; }
    public RelayCommand CancelScriptCommand { get; }
    public AsyncRelayCommand FeedSelectedFeederCommand { get; }
    public AsyncRelayCommand MoveToSelectedFeederCommand { get; }
    public RelayCommand DepleteSelectedFeederCommand { get; }
    public RelayCommand ResetAllFeedersCommand { get; }
    public RelayCommand ScanDiagnosticsCommand { get; }
    public AsyncRelayCommand FixSelectedIssueCommand { get; }
    public AsyncRelayCommand CalibrateUnitsPerPixelCommand { get; }
    public RelayCommand RecordNozzleStampCommand { get; }
    public RelayCommand RecordCameraCenterAndSolveOffsetCommand { get; }
    public RelayCommand ApplyCalibrationSettingsCommand { get; }
    public AsyncRelayCommand MoveToBottomCameraCommand { get; }
    public AsyncRelayCommand CalibrateNozzleRunoutCommand { get; }
    public AsyncRelayCommand CalibrateLensDistortionCommand { get; }
    public AsyncRelayCommand SaveConfigCommand { get; }

    public MainViewModel(
        IMachine machine,
        SwitchableDriver switchableDriver,
        SwitchableCamera switchableCamera,
        IConfigurationStore configStore,
        MachineConfiguration configuration,
        FeederRegistry feederRegistry,
        FiducialLocator fiducialLocator,
        BottomVisionAligner bottomVision,
        TspJobPlanner tspPlanner,
        JobExecutionStateMachine jobEngine,
        BoardImportService importService,
        DiagnosticsEngine diagnosticsEngine,
        RoslynScriptEngine scriptEngine,
        PhysicalCalibrationService calibrationService)
    {
        _machine = machine;
        _switchableDriver = switchableDriver;
        _switchableCamera = switchableCamera;
        _configStore = configStore;
        _configuration = configuration;
        _feederRegistry = feederRegistry;
        _fiducialLocator = fiducialLocator;
        _bottomVision = bottomVision;
        _tspPlanner = tspPlanner;
        _jobEngine = jobEngine;
        _importService = importService;
        _diagnosticsEngine = diagnosticsEngine;
        _scriptEngine = scriptEngine;
        _calibrationService = calibrationService;

        _calNozzleOffsetX = _configuration.Calibration.NozzleHeadOffsets.X;
        _calNozzleOffsetY = _configuration.Calibration.NozzleHeadOffsets.Y;
        _calBottomCamX = _configuration.Calibration.BottomCameraLocation.X;
        _calBottomCamY = _configuration.Calibration.BottomCameraLocation.Y;
        _calSafeZMm = _configuration.Calibration.SafeZMm;

        Placements = new ObservableCollection<Placement>(_configuration.DemoBoard.Placements);
        ScriptPresets = RoslynScriptEngine.GetBuiltInPresets();

        _currentLocation = _machine.CurrentLocation;
        _machineState = _machine.State;
        _isEnabled = _machine.IsEnabled;
        _isHomed = _machine.IsHomed;

        _selectedCameraSource = _switchableCamera.ActiveSource;
        _activeCameraText = _switchableCamera.Name;
        _selectedDriverMode = _switchableDriver.ActiveMode;
        _activeDriverText = _switchableDriver.Name;
        _selectedSerialPort = _configuration.GcodeDriver.SerialPortName;
        _serialBaudRate = _configuration.GcodeDriver.BaudRate;
        _tcpHost = _configuration.GcodeDriver.TcpHost;
        _tcpPort = _configuration.GcodeDriver.TcpPort;

        _scaleX = _configuration.AxisTransform.ScaleX;
        _scaleY = _configuration.AxisTransform.ScaleY;
        _skewXY = _configuration.AxisTransform.SkewXY;
        _backlashXMm = _configuration.AxisTransform.BacklashXMm;
        _backlashYMm = _configuration.AxisTransform.BacklashYMm;

        _machine.LocationChanged += OnMachineLocationChanged;
        _machine.StateChanged += OnMachineStateChanged;
        _machine.LogEmitted += AddLog;
        _switchableDriver.GcodeTrafficLogged += OnGcodeTrafficLogged;
        _jobEngine.ProgressChanged += OnJobProgressChanged;
        _jobEngine.LogEmitted += AddLog;

        ToggleEnableCommand = new AsyncRelayCommand(ToggleEnableAsync, onError: HandleError);
        HomeCommand = new AsyncRelayCommand(() => _machine.HomeAsync(), () => IsEnabled && !IsJobRunning, HandleError);
        EmergencyStopCommand = new AsyncRelayCommand(TriggerEmergencyStopAsync, onError: HandleError);
        ToggleVacuumCommand = new AsyncRelayCommand(ToggleVacuumAsync, () => IsEnabled && !IsJobRunning, HandleError);

        JogXPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dx: JogStepMm, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogXMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dx: -JogStepMm, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogYPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dy: JogStepMm, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogYMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dy: -JogStepMm, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogZPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dz: Math.Min(JogStepMm, 5.0), speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogZMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dz: -Math.Min(JogStepMm, 5.0), speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogCPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dc: JogAngleDeg, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);
        JogCMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dc: -JogAngleDeg, speedFactor: SpeedFactor), () => IsEnabled && !IsJobRunning, HandleError);

        MoveToSelectedPlacementCommand = new AsyncRelayCommand(MoveToSelectedPlacementAsync, () => IsEnabled && !IsJobRunning && SelectedPlacement is not null, HandleError);
        StartJobCommand = new AsyncRelayCommand(StartJobAsync, () => IsEnabled && !IsJobRunning, HandleError);
        PauseResumeJobCommand = new RelayCommand(PauseOrResumeJob, () => IsJobRunning);
        StepJobCommand = new RelayCommand(() => _jobEngine.StepOnce(), () => JobState == JobExecutionState.Paused);
        StopJobCommand = new RelayCommand(() => _jobEngine.Cancel(), () => IsJobRunning);

        OptimizeTspCommand = new RelayCommand(OptimizeTspRoute, () => !IsJobRunning);
        ImportEdaFileCommand = new RelayCommand(ImportEdaFile, () => !IsJobRunning);

        TestFiducialVisionCommand = new AsyncRelayCommand(TestFiducialVisionAsync, onError: HandleError);
        TestBottomVisionCommand = new AsyncRelayCommand(TestBottomVisionAsync, onError: HandleError);

        SwitchCameraSourceCommand = new AsyncRelayCommand(SwitchCameraSourceAsync, () => !IsJobRunning, HandleError);
        SwitchDriverCommand = new AsyncRelayCommand(SwitchDriverAsync, () => !IsJobRunning, HandleError);
        RefreshPortsCommand = new RelayCommand(RefreshSerialPorts);
        ApplyAxisTransformCommand = new RelayCommand(ApplyAxisTransform);
        SendGcodeCommand = new AsyncRelayCommand(SendManualGcodeAsync, onError: HandleError);
        ClearGcodeTerminalCommand = new RelayCommand(() => GcodeTerminalLines.Clear());

        RunScriptCommand = new AsyncRelayCommand(RunScriptAsync, () => !IsScriptRunning && !IsJobRunning, HandleError);
        CancelScriptCommand = new RelayCommand(() => _scriptCts?.Cancel(), () => IsScriptRunning);

        FeedSelectedFeederCommand = new AsyncRelayCommand(FeedSelectedFeederAsync, () => SelectedFeeder is not null && !IsJobRunning, HandleError);
        MoveToSelectedFeederCommand = new AsyncRelayCommand(MoveToSelectedFeederAsync, () => IsEnabled && SelectedFeeder is not null && !IsJobRunning, HandleError);
        DepleteSelectedFeederCommand = new RelayCommand(DepleteSelectedFeeder, () => SelectedFeeder is not null && !IsJobRunning);
        ResetAllFeedersCommand = new RelayCommand(() =>
        {
            _feederRegistry.ResetAll();
            RefreshFeederList();
            AddLog("All feeders reset to full capacity.");
        });

        ScanDiagnosticsCommand = new RelayCommand(ScanDiagnostics);
        FixSelectedIssueCommand = new AsyncRelayCommand(
            FixSelectedIssueAsync,
            () => SelectedIssue is not null && SelectedIssue.Source.Solutions.Count > 0,
            HandleError);

        CalibrateUnitsPerPixelCommand = new AsyncRelayCommand(CalibrateUnitsPerPixelAsync, () => IsEnabled && !IsJobRunning, HandleError);
        RecordNozzleStampCommand = new RelayCommand(RecordNozzleStampLocation);
        RecordCameraCenterAndSolveOffsetCommand = new RelayCommand(RecordCameraCenterAndSolveOffset);
        ApplyCalibrationSettingsCommand = new RelayCommand(ApplyCalibrationSettings);
        MoveToBottomCameraCommand = new AsyncRelayCommand(MoveToBottomCameraAsync, () => IsEnabled && !IsJobRunning, HandleError);
        CalibrateNozzleRunoutCommand = new AsyncRelayCommand(CalibrateNozzleRunoutAsync, () => IsEnabled && !IsJobRunning, HandleError);
        CalibrateLensDistortionCommand = new AsyncRelayCommand(CalibrateLensDistortionAsync, () => !IsJobRunning, HandleError);

        SaveConfigCommand = new AsyncRelayCommand(SaveConfigAsync, onError: HandleError);

        // 全部 Command 初始化完毕后再给属性赋初值
        SelectedPlacement = Placements.FirstOrDefault();
        SelectedScriptPreset = ScriptPresets.FirstOrDefault();
        RefreshSerialPorts();
        RefreshFeederList();
        SyncVisionStagesFromActivePipeline();
        AddLog($"Loaded config: {ConfigPath}");
    }

    public async Task InitializeAsync()
    {
        await TopCamera.StartStreamingAsync();
        await ToggleEnableAsync();
        // 启动后直接移动至 pnp-test.png 上第一块演示板中心 (22.5, 18.7)
        double centerX = _configuration.DemoBoard.OriginOffset.X + _configuration.DemoBoard.WidthMm * 0.5;
        double centerY = _configuration.DemoBoard.OriginOffset.Y + _configuration.DemoBoard.HeightMm * 0.5;
        await _machine.MoveToAsync(new Location(centerX, centerY, 0, 0), SpeedFactor);
        ScanDiagnostics();
        await _scriptEngine.RunEventHookAsync("Startup", CreateScriptGlobals(CancellationToken.None));
        AddLog($"System ready: {_switchableCamera.Name} positioned over PCB center ({centerX:F1}, {centerY:F1}).");
    }

    public async Task HandleClickToMoveAsync(double dxMm, double dyMm)
    {
        if (!IsEnabled || IsJobRunning) return;
        try { await _machine.JogAsync(dx: dxMm, dy: dyMm, speedFactor: SpeedFactor); }
        catch (Exception ex) { HandleError(ex); }
    }

    private async Task SwitchCameraSourceAsync()
    {
        StatusMessage = $"正在切换相机源 -> {SelectedCameraSource}...";
        await _switchableCamera.SwitchSourceAsync(SelectedCameraSource);
        ActiveCameraText = _switchableCamera.Name;
        StatusMessage = $"已切换相机源：{ActiveCameraText}";
        AddLog($"[Camera] Switched source -> {ActiveCameraText}");
    }

    private async Task SwitchDriverAsync()
    {
        _configuration.GcodeDriver.SerialPortName = SelectedSerialPort;
        _configuration.GcodeDriver.BaudRate = SerialBaudRate;
        _configuration.GcodeDriver.TcpHost = TcpHost;
        _configuration.GcodeDriver.TcpPort = TcpPort;
        ApplyAxisTransform();

        await _switchableDriver.SwitchModeAsync(SelectedDriverMode);
        await _machine.SetEnabledAsync(true);
        IsEnabled = _machine.IsEnabled;
        ActiveDriverText = _switchableDriver.Name;
        StatusMessage = $"已切换运动驱动：{ActiveDriverText}";
        AddLog($"[Driver] Active driver -> {ActiveDriverText}");
        ScanDiagnostics();
    }

    private void RefreshSerialPorts()
    {
        var ports = SwitchableDriver.GetAvailableSerialPorts();
        SerialPorts.Clear();
        foreach (var p in ports) SerialPorts.Add(p);
        if (!SerialPorts.Contains(SelectedSerialPort))
        {
            SelectedSerialPort = SerialPorts.FirstOrDefault() ?? "COM3";
        }
    }

    private void ApplyAxisTransform()
    {
        _configuration.AxisTransform.ScaleX = ScaleX;
        _configuration.AxisTransform.ScaleY = ScaleY;
        _configuration.AxisTransform.SkewXY = SkewXY;
        _configuration.AxisTransform.BacklashXMm = BacklashXMm;
        _configuration.AxisTransform.BacklashYMm = BacklashYMm;
        _switchableDriver.ApplyAxisTransformConfig();
        StatusMessage = $"已应用轴校正：Scale({ScaleX:F4},{ScaleY:F4}) Skew={SkewXY:F5} Backlash=({BacklashXMm:F3},{BacklashYMm:F3})mm";
    }

    private async Task SendManualGcodeAsync()
    {
        if (string.IsNullOrWhiteSpace(GcodeInputLine)) return;
        string cmd = GcodeInputLine.Trim();
        await _switchableDriver.SendRawGcodeAsync(cmd);
        StatusMessage = $"Sent G-code: {cmd}";
    }

    private async Task RunScriptAsync()
    {
        _scriptCts?.Dispose();
        _scriptCts = new CancellationTokenSource();
        IsScriptRunning = true;
        ScriptOutput = "正在通过 Roslyn 编译并执行 C# 脚本...";

        try
        {
            var globals = CreateScriptGlobals(_scriptCts.Token);
            var result = await _scriptEngine.ExecuteAsync(ScriptCode, globals, _scriptCts.Token);

            if (result.Success)
            {
                ScriptOutput = $"[成功 | {result.ElapsedMs:F1}ms] ReturnValue = {result.ReturnValue ?? "(void)"}";
                AddLog($"[Roslyn] Script completed in {result.ElapsedMs:F1}ms.");
            }
            else
            {
                ScriptOutput = $"[失败 | {result.ElapsedMs:F1}ms]\n" + string.Join("\n", result.Diagnostics.Count > 0 ? result.Diagnostics : [result.ErrorMessage ?? "Unknown error"]);
                AddLog($"[Roslyn ERROR] {result.ErrorMessage}");
            }
        }
        finally
        {
            IsScriptRunning = false;
        }
    }

    private ScriptGlobals CreateScriptGlobals(CancellationToken ct) =>
        new(_machine, _configuration, _feederRegistry, AddLog, ct);

    private async Task StartJobAsync()
    {
        try
        {
            StatusMessage = "Running full SMT job (Fiducial -> TSP -> Pick -> BottomVision -> Place)...";
            await _scriptEngine.RunEventHookAsync("Job.Starting", CreateScriptGlobals(CancellationToken.None));

            var plan = await _jobEngine.RunBoardAsync(
                _configuration.DemoBoard,
                speedFactor: SpeedFactor,
                enableFiducials: true,
                enableBottomVision: true);

            BoardTransformText = $"BoardTransform: {_jobEngine.LastBoardTransform}";
            await _scriptEngine.RunEventHookAsync("Job.Completed", CreateScriptGlobals(CancellationToken.None));

            RefreshPlacementsGrid();
            RefreshFeederList();
            ScanDiagnostics();
            StatusMessage = $"SMT Job Completed! TSP Travel: {plan.OriginalTravelMm:F1}mm -> {plan.OptimizedTravelMm:F1}mm";
        }
        catch (OperationCanceledException)
        {
            StatusMessage = "SMT Job Stopped.";
            RefreshPlacementsGrid();
            RefreshFeederList();
        }
    }

    private void PauseOrResumeJob()
    {
        if (JobState == JobExecutionState.Paused) _jobEngine.Resume();
        else _jobEngine.Pause();
    }

    private void OptimizeTspRoute()
    {
        var plan = _tspPlanner.Plan(_configuration.DemoBoard, _feederRegistry, _machine.CurrentLocation);
        var fiducials = _configuration.DemoBoard.Placements.Where(p => p.Type == PlacementType.Fiducial).ToList();
        var others = _configuration.DemoBoard.Placements.Where(p => p.Type == PlacementType.Ignore).ToList();

        var reordered = new List<Placement>();
        reordered.AddRange(fiducials);
        reordered.AddRange(plan.Sequence.Select(s => s.Placement));
        reordered.AddRange(others);

        _configuration.DemoBoard.Placements = reordered;
        RefreshPlacementsGrid();

        double saved = Math.Max(0, plan.OriginalTravelMm - plan.OptimizedTravelMm);
        StatusMessage = $"TSP 优化完成：总行程 {plan.OriginalTravelMm:F1}mm → {plan.OptimizedTravelMm:F1}mm (缩短 {saved:F1}mm)";
        AddLog($"[TSP] {StatusMessage}");
    }

    private void ImportEdaFile()
    {
        var dialog = new OpenFileDialog
        {
            Title = "导入 EDA 贴片坐标文件 (KiCad .pos / Altium CSV)",
            Filter = "SMT Pick & Place Files (*.pos;*.csv)|*.pos;*.csv|All Files (*.*)|*.*"
        };

        if (dialog.ShowDialog() != true) return;

        try
        {
            var result = _importService.ImportFile(dialog.FileName, _configuration.DemoBoard.OriginOffset);
            _configuration.DemoBoard.Placements = result.Placements.ToList();
            foreach (var pkg in result.DiscoveredPackages)
            {
                if (!_configuration.Packages.Any(p => p.Id.Equals(pkg.Id, StringComparison.OrdinalIgnoreCase)))
                    _configuration.Packages.Add(pkg);
            }
            foreach (var part in result.DiscoveredParts)
            {
                if (!_configuration.Parts.Any(p => p.Id.Equals(part.Id, StringComparison.OrdinalIgnoreCase)))
                    _configuration.Parts.Add(part);
            }

            RefreshPlacementsGrid();
            ScanDiagnostics();
            StatusMessage = $"已导入 {result.SourceFormat}：{result.Placements.Count} 个点位（发现 {result.DiscoveredParts.Count} 种物料）";
            AddLog($"[Import] {StatusMessage} from {dialog.FileName}");
        }
        catch (Exception ex) { HandleError(ex); }
    }

    private async Task TestFiducialVisionAsync()
    {
        _activeVisionPipelineMode = "Fiducial";
        _lastVisionSourceFrame = await TopCamera.CaptureSingleAsync();
        SyncVisionStagesFromActivePipeline();
        ReRunActiveVisionPipeline();
    }

    private Task TestBottomVisionAsync()
    {
        _activeVisionPipelineMode = "Bottom";
        var pkg = _configuration.Packages.FirstOrDefault(p => p.Id == "QFP-32")
                  ?? new Package { Id = "QFP-32", BodyWidthMm = 7.0, BodyLengthMm = 7.0 };
        _lastVisionSourceFrame = _bottomVision.RenderSimulatedBottomFrame(pkg, 0.35, -0.22, 6.5);
        SyncVisionStagesFromActivePipeline();
        ReRunActiveVisionPipeline();
        return Task.CompletedTask;
    }

    private VisionPipeline GetActiveVisionPipeline() =>
        _activeVisionPipelineMode == "Bottom" ? _bottomVision.Pipeline : _fiducialLocator.Pipeline;

    private void SyncVisionStagesFromActivePipeline()
    {
        var pipeline = GetActiveVisionPipeline();
        _suppressVisionReRun = true;
        try
        {
            var blur = pipeline.Stages.OfType<GaussianBlurStage>().FirstOrDefault();
            var thresh = pipeline.Stages.OfType<ThresholdStage>().FirstOrDefault();
            var morph = pipeline.Stages.OfType<MorphologyStage>().FirstOrDefault();

            if (blur is not null) VisionBlurKernel = blur.KernelSize;
            if (thresh is not null)
            {
                VisionThresholdValue = thresh.ThresholdValue;
                VisionUseOtsu = thresh.UseOtsu;
            }
            if (morph is not null) VisionMorphKernel = morph.KernelSize;

            VisionStages.Clear();
            foreach (var stage in pipeline.Stages)
            {
                VisionStages.Add(new VisionStageItemView(stage, ReRunActiveVisionPipeline));
            }
        }
        finally
        {
            _suppressVisionReRun = false;
        }
    }

    private void ApplyVisionParamsAndReRun()
    {
        if (_suppressVisionReRun) return;
        var pipeline = GetActiveVisionPipeline();
        foreach (var blur in pipeline.Stages.OfType<GaussianBlurStage>()) blur.KernelSize = VisionBlurKernel;
        foreach (var thresh in pipeline.Stages.OfType<ThresholdStage>())
        {
            thresh.ThresholdValue = VisionThresholdValue;
            thresh.UseOtsu = VisionUseOtsu;
        }
        foreach (var morph in pipeline.Stages.OfType<MorphologyStage>()) morph.KernelSize = VisionMorphKernel;

        ReRunActiveVisionPipeline();
    }

    private void ReRunActiveVisionPipeline()
    {
        if (_lastVisionSourceFrame is null) return;

        var pipeline = GetActiveVisionPipeline();
        var run = pipeline.Execute(_lastVisionSourceFrame, captureStageSnapshots: true);
        var resultByName = run.StageResults.ToDictionary(r => r.StageName, StringComparer.OrdinalIgnoreCase);

        foreach (var item in VisionStages)
        {
            if (resultByName.TryGetValue(item.StageName, out var r))
            {
                item.Success = r.Success;
                item.ElapsedMs = r.ElapsedMs;
                item.Message = r.Message ?? string.Empty;
                item.PreviewSnapshot = r.PreviewSnapshot;
            }
            else
            {
                item.Success = false;
                item.ElapsedMs = 0;
                item.Message = "(Disabled)";
                item.PreviewSnapshot = null;
            }
        }

        // 若用户已选中某个启用中的 Stage，优先展示该步骤中间图；否则展示最终图
        var previewFrame = SelectedVisionStage?.PreviewSnapshot ?? run.FinalPreviewFrame;
        VisionPreviewImage = CreateBitmapSource(previewFrame);

        if (_activeVisionPipelineMode == "Fiducial")
        {
            VisionSummaryText = run.FinalModel is DetectedCircle c
                ? $"[Fiducial OK] ({c.CenterX:F1}, {c.CenterY:F1}) R={c.RadiusPx:F1}px | 点击左侧任意 Stage 查看该步中间图"
                : "[Fiducial Miss] 未检测到 Mark 点（可拖动阈值滑块或移动至 FID1/FID2 上方）";
        }
        else
        {
            VisionSummaryText = run.FinalModel is DetectedRotatedRect rect
                ? $"[Bottom OK] Center({rect.CenterX:F1}, {rect.CenterY:F1}) Ang={rect.AngleDeg:F2}° | 点击任意 Stage 查看中间图"
                : "[Bottom Miss] 未检测到元件轮廓";
        }
    }

    private async Task FeedSelectedFeederAsync()
    {
        if (SelectedFeeder is null) return;
        await SelectedFeeder.Source.FeedAsync(_machine.DefaultHead.DefaultNozzle);
        AddLog($"[Feeder] Fed {SelectedFeeder.Name}, next pick={SelectedFeeder.Source.PickLocation}");
        RefreshFeederList();
        ScanDiagnostics();
    }

    private async Task MoveToSelectedFeederAsync()
    {
        if (SelectedFeeder is null) return;
        await _machine.MoveToAsync(SelectedFeeder.Source.PickLocation.Derive(z: 0), SpeedFactor);
    }

    private void DepleteSelectedFeeder()
    {
        if (SelectedFeeder is null) return;
        var cfg = _configuration.Feeders.FirstOrDefault(f => f.Id == SelectedFeeder.Id);
        if (cfg is not null)
        {
            cfg.FeedCount = SelectedFeeder.Capacity;
            RefreshFeederList();
            ScanDiagnostics();
            AddLog($"[Feeder Test] 已将 {SelectedFeeder.Name} 置为缺料状态（运行贴片作业可测试故障恢复弹窗）。");
        }
    }

    private void ScanDiagnostics()
    {
        var ctx = new DiagnosticsContext(_machine, _configuration, _feederRegistry, _configuration.DemoBoard);
        var issues = _diagnosticsEngine.Scan(ctx);

        RunOnUi(() =>
        {
            DiagnosticIssues.Clear();
            foreach (var issue in issues)
            {
                string solutionTitle = issue.Solutions.FirstOrDefault()?.Title ?? "（无自动修复项）";
                DiagnosticIssues.Add(new DiagnosticIssueView(
                    issue.Id, issue.Category, issue.Severity, issue.Title, issue.Description, solutionTitle, issue));
            }
            SelectedIssue = DiagnosticIssues.FirstOrDefault();
            AddLog($"[Diagnostics] Scan completed: {issues.Count} issue(s) found.");
        });
    }

    private async Task FixSelectedIssueAsync()
    {
        if (SelectedIssue is null || SelectedIssue.Source.Solutions.Count == 0) return;
        var action = SelectedIssue.Source.Solutions[0];
        await action.ExecuteAsync(CancellationToken.None);
        AddLog($"[Diagnostics] Executed solution: {action.Title}");
        RefreshFeederList();
        ScanDiagnostics();
    }

    private async Task ToggleEnableAsync()
    {
        await _machine.SetEnabledAsync(!IsEnabled);
        IsEnabled = _machine.IsEnabled;
        IsHomed = _machine.IsHomed;
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
        StatusMessage = IsEnabled ? "Machine Enabled" : "Machine Disabled";
        ScanDiagnostics();
    }

    private async Task TriggerEmergencyStopAsync()
    {
        _jobEngine.Cancel();
        _scriptCts?.Cancel();
        await _machine.EmergencyStopAsync();
        IsEnabled = _machine.IsEnabled;
        IsHomed = _machine.IsHomed;
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
        StatusMessage = "EMERGENCY STOP — 机台已紧急制动";
        ScanDiagnostics();
    }

    private async Task ToggleVacuumAsync()
    {
        await _machine.DefaultHead.DefaultNozzle.SetVacuumAsync(!IsVacuumOn);
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
    }

    private async Task MoveToSelectedPlacementAsync()
    {
        if (SelectedPlacement is null) return;
        await _machine.MoveToAsync(SelectedPlacement.Location.Derive(z: 0), SpeedFactor);
        StatusMessage = $"Arrived at {SelectedPlacement.Id}";
    }

    private async Task CalibrateUnitsPerPixelAsync()
    {
        var fid = _configuration.DemoBoard.Placements.FirstOrDefault(p => p.Type == PlacementType.Fiducial);
        var refLoc = fid?.Location ?? CurrentLocation;
        StatusMessage = "正在执行像素当量双步标定（移动 2mm 测 Mark 点像素位移）...";
        var res = await _calibrationService.CalibrateUnitsPerPixelAsync(_machine, _configuration, refLoc, stepXMm: 2.0, stepYMm: 0.0, speedFactor: SpeedFactor);
        CalibrationSummary = res.Summary;
        StatusMessage = res.Summary;
        AddLog($"[Calibration] {res.Summary}");
    }

    private void RecordNozzleStampLocation()
    {
        _recordedStampLoc = CurrentLocation;
        CalibrationSummary = $"[Step 1/2] 已记录吸嘴压印坐标: {_recordedStampLoc}。请移动顶视相机对准压印中心后点「计算并应用偏心」。";
        AddLog($"[Calibration] Recorded Nozzle stamp location: {_recordedStampLoc}");
    }

    private void RecordCameraCenterAndSolveOffset()
    {
        if (_recordedStampLoc is null)
        {
            CalibrationSummary = "请先点击「1. 记录当前吸嘴压印坐标」。";
            return;
        }
        _recordedCamCenterLoc = CurrentLocation;
        var offset = PhysicalCalibrationService.ComputeAndApplyNozzleHeadOffset(_configuration, _recordedStampLoc.Value, _recordedCamCenterLoc.Value);
        CalNozzleOffsetX = offset.X;
        CalNozzleOffsetY = offset.Y;
        CalibrationSummary = $"[HeadOffset OK] 已解算并应用吸嘴相对相机偏心: ({offset.X:F3}, {offset.Y:F3}) mm";
        AddLog($"[Calibration] {CalibrationSummary}");
    }

    private void ApplyCalibrationSettings()
    {
        _configuration.Calibration.NozzleHeadOffsets = new Location(CalNozzleOffsetX, CalNozzleOffsetY, 0, 0);
        _configuration.Calibration.BottomCameraLocation = new Location(CalBottomCamX, CalBottomCamY, 0, 0);
        _configuration.Calibration.SafeZMm = CalSafeZMm;
        CalibrationSummary = $"已应用标定参数：HeadOffset=({CalNozzleOffsetX:F3},{CalNozzleOffsetY:F3}), BottomCam=({CalBottomCamX:F1},{CalBottomCamY:F1}), SafeZ={CalSafeZMm:F1}mm";
        AddLog($"[Calibration] {CalibrationSummary}");
    }

    private async Task MoveToBottomCameraAsync()
    {
        ApplyCalibrationSettings();
        var target = _configuration.Calibration.BottomCameraLocation.Derive(z: _configuration.Calibration.SafeZMm);
        await _machine.MoveNozzleToAsync(target, SpeedFactor, moveToSafeZFirst: true);
        StatusMessage = $"已移动吸嘴至固定下视相机上方 ({target.X:F1}, {target.Y:F1})";
    }

    private async Task CalibrateNozzleRunoutAsync()
    {
        ApplyCalibrationSettings();
        StatusMessage = "正在执行 12 角度 (0°~330°) 吸嘴旋转偏心 Runout 最小二乘圆拟合...";
        var res = await _calibrationService.CalibrateNozzleRunoutAsync(_machine, _configuration, sampleCount: 12, speedFactor: SpeedFactor);
        CalibrationPreviewImage = CreateBitmapSource(res.VisualizationFrame);
        CalibrationSummary = res.Summary;
        StatusMessage = res.Summary;
        OnPropertyChanged(nameof(RunoutStatusText));
        AddLog($"[Calibration] {res.Summary}");
    }

    private Task CalibrateLensDistortionAsync()
    {
        StatusMessage = "正在执行 6 视角棋盘格张氏标定 (OpenCV CalibrateCamera)...";
        var views = PhysicalCalibrationService.GenerateSyntheticChessboardViews(new OpenCvSharp.Size(7, 5), viewCount: 6);
        try
        {
            var res = PhysicalCalibrationService.CalibrateLensDistortion(views, new OpenCvSharp.Size(7, 5), squareSizeMm: 2.0f, _configuration);
            CalibrationSummary = res.Summary;
            StatusMessage = res.Summary;
            AddLog($"[Calibration] {res.Summary}");
        }
        finally
        {
            foreach (var v in views) v.Dispose();
        }
        return Task.CompletedTask;
    }

    private async Task SaveConfigAsync()
    {
        _configuration.DefaultSpeedFactor = SpeedFactor;
        ApplyAxisTransform();
        ApplyCalibrationSettings();
        await _configStore.SaveAsync(_configuration);
        AddLog($"Configuration saved to {_configStore.ConfigFilePath}");
        StatusMessage = "配置已原子保存";
    }

    private void OnGcodeTrafficLogged(string line)
    {
        RunOnUi(() =>
        {
            GcodeTerminalLines.Insert(0, $"[{DateTime.Now:HH:mm:ss.fff}] {line}");
            if (GcodeTerminalLines.Count > 250) GcodeTerminalLines.RemoveAt(GcodeTerminalLines.Count - 1);
        });
    }

    private void OnJobProgressChanged(JobProgress progress)
    {
        RunOnUi(() =>
        {
            JobState = progress.State;
            if (progress.TotalCount > 0)
            {
                JobTotalCount = progress.TotalCount;
                JobCompletedCount = progress.CompletedCount;
            }
            StatusMessage = progress.Message;
            IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;

            if (progress.LatestVisionFrame is not null)
            {
                VisionPreviewImage = CreateBitmapSource(progress.LatestVisionFrame);
                VisionSummaryText = progress.Message;
            }

            if (progress.State is JobExecutionState.Picking or JobExecutionState.Placing or JobExecutionState.Completed)
            {
                RefreshPlacementsGrid();
                RefreshFeederList();
            }
        });
    }

    private void RefreshPlacementsGrid()
    {
        RunOnUi(() =>
        {
            var prevId = SelectedPlacement?.Id;
            Placements.Clear();
            foreach (var p in _configuration.DemoBoard.Placements) Placements.Add(p);
            SelectedPlacement = Placements.FirstOrDefault(p => p.Id == prevId) ?? Placements.FirstOrDefault();
        });
    }

    private void RefreshFeederList()
    {
        RunOnUi(() =>
        {
            _feederRegistry.SyncWith(_configuration.Feeders);
            var prevId = SelectedFeeder?.Id;
            Feeders.Clear();
            foreach (var f in _feederRegistry.Feeders)
            {
                Feeders.Add(new FeederRowView(
                    f.Id, f.Name, f.Kind, f.PartId, f.PickLocation.ToString(),
                    f.FeedCount, f.Capacity, f.RemainingCount, f));
            }
            SelectedFeeder = Feeders.FirstOrDefault(f => f.Id == prevId) ?? Feeders.FirstOrDefault();
        });
    }

    private void OnMachineLocationChanged(Location location) => RunOnUi(() => CurrentLocation = location);

    private void OnMachineStateChanged(MachineState state) => RunOnUi(() =>
    {
        MachineState = state;
        IsEnabled = _machine.IsEnabled;
        IsHomed = _machine.IsHomed;
    });

    private void AddLog(string message)
    {
        RunOnUi(() =>
        {
            Logs.Insert(0, new LogEntry(DateTime.Now.ToString("HH:mm:ss.fff"), message));
            if (Logs.Count > 300) Logs.RemoveAt(Logs.Count - 1);
        });
    }

    private void HandleError(Exception ex)
    {
        StatusMessage = $"Error: {ex.Message}";
        AddLog($"[ERROR] {ex.Message}");
    }

    private void RefreshCommandStates()
    {
        HomeCommand?.NotifyCanExecuteChanged();
        ToggleVacuumCommand?.NotifyCanExecuteChanged();
        JogXPlusCommand?.NotifyCanExecuteChanged();
        JogXMinusCommand?.NotifyCanExecuteChanged();
        JogYPlusCommand?.NotifyCanExecuteChanged();
        JogYMinusCommand?.NotifyCanExecuteChanged();
        JogZPlusCommand?.NotifyCanExecuteChanged();
        JogZMinusCommand?.NotifyCanExecuteChanged();
        JogCPlusCommand?.NotifyCanExecuteChanged();
        JogCMinusCommand?.NotifyCanExecuteChanged();
        MoveToSelectedPlacementCommand?.NotifyCanExecuteChanged();
        StartJobCommand?.NotifyCanExecuteChanged();
        PauseResumeJobCommand?.NotifyCanExecuteChanged();
        StepJobCommand?.NotifyCanExecuteChanged();
        StopJobCommand?.NotifyCanExecuteChanged();
        OptimizeTspCommand?.NotifyCanExecuteChanged();
        ImportEdaFileCommand?.NotifyCanExecuteChanged();
        SwitchCameraSourceCommand?.NotifyCanExecuteChanged();
        SwitchDriverCommand?.NotifyCanExecuteChanged();
        RunScriptCommand?.NotifyCanExecuteChanged();
        FeedSelectedFeederCommand?.NotifyCanExecuteChanged();
        MoveToSelectedFeederCommand?.NotifyCanExecuteChanged();
        DepleteSelectedFeederCommand?.NotifyCanExecuteChanged();
        FixSelectedIssueCommand?.NotifyCanExecuteChanged();
        CalibrateUnitsPerPixelCommand?.NotifyCanExecuteChanged();
        MoveToBottomCameraCommand?.NotifyCanExecuteChanged();
        CalibrateNozzleRunoutCommand?.NotifyCanExecuteChanged();
        CalibrateLensDistortionCommand?.NotifyCanExecuteChanged();
    }

    private static BitmapSource CreateBitmapSource(CameraFrame frame)
    {
        var bmp = BitmapSource.Create(
            frame.Width, frame.Height, 96, 96,
            PixelFormats.Bgra32, null, frame.BgraPixels, frame.Stride);
        bmp.Freeze();
        return bmp;
    }

    private static void RunOnUi(Action action)
    {
        var dispatcher = Application.Current?.Dispatcher;
        if (dispatcher is null || dispatcher.CheckAccess()) action();
        else dispatcher.BeginInvoke(action);
    }
}

using System.Collections.ObjectModel;
using System.Windows;
using OpenPnP.Core.Geometry;
using OpenPnP.Core.Models;
using OpenPnP.Core.Spi;
using OpenPnP.Persistence;
using OpenPnP.Wpf.Mvvm;

namespace OpenPnP.Wpf.ViewModels;

public sealed record LogEntry(string Timestamp, string Message);

public sealed class MainViewModel : ObservableObject
{
    private readonly IMachine _machine;
    private readonly IConfigurationStore _configStore;
    private readonly MachineConfiguration _configuration;
    private CancellationTokenSource? _demoCts;

    private Location _currentLocation;
    private MachineState _machineState;
    private bool _isEnabled;
    private bool _isHomed;
    private bool _isVacuumOn;
    private double _jogStepMm = 5.0;
    private double _jogAngleDeg = 15.0;
    private double _speedFactor = 1.0;
    private Placement? _selectedPlacement;
    private string _statusMessage = "Ready (Simulation Mode)";

    public string WindowTitle => $"{_configuration.MachineName} — OpenPnP.Net";
    public string ConfigPath => _configStore.ConfigFilePath;
    public ICamera TopCamera => _machine.DefaultHead.DefaultCamera;

    public ObservableCollection<Placement> Placements { get; }
    public ObservableCollection<LogEntry> Logs { get; } = [];
    public double[] JogStepOptions { get; } = [0.1, 1.0, 5.0, 10.0, 25.0];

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

    public bool IsHomed
    {
        get => _isHomed;
        private set => SetProperty(ref _isHomed, value);
    }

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

    public double JogStepMm
    {
        get => _jogStepMm;
        set => SetProperty(ref _jogStepMm, value);
    }

    public double JogAngleDeg
    {
        get => _jogAngleDeg;
        set => SetProperty(ref _jogAngleDeg, value);
    }

    public double SpeedFactor
    {
        get => _speedFactor;
        set => SetProperty(ref _speedFactor, Math.Clamp(value, 0.2, 3.0));
    }

    public Placement? SelectedPlacement
    {
        get => _selectedPlacement;
        set
        {
            if (SetProperty(ref _selectedPlacement, value))
            {
                MoveToSelectedPlacementCommand.NotifyCanExecuteChanged();
            }
        }
    }

    public string StatusMessage
    {
        get => _statusMessage;
        private set => SetProperty(ref _statusMessage, value);
    }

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
    public AsyncRelayCommand RunDemoTourCommand { get; }
    public AsyncRelayCommand SaveConfigCommand { get; }

    public MainViewModel(
        IMachine machine,
        IConfigurationStore configStore,
        MachineConfiguration configuration)
    {
        _machine = machine;
        _configStore = configStore;
        _configuration = configuration;

        Placements = new ObservableCollection<Placement>(_configuration.DemoBoard.Placements);
        SelectedPlacement = Placements.FirstOrDefault();

        _currentLocation = _machine.CurrentLocation;
        _machineState = _machine.State;
        _isEnabled = _machine.IsEnabled;
        _isHomed = _machine.IsHomed;

        _machine.LocationChanged += OnMachineLocationChanged;
        _machine.StateChanged += OnMachineStateChanged;
        _machine.LogEmitted += AddLog;

        ToggleEnableCommand = new AsyncRelayCommand(ToggleEnableAsync, onError: HandleError);
        HomeCommand = new AsyncRelayCommand(() => _machine.HomeAsync(), () => IsEnabled, HandleError);
        EmergencyStopCommand = new AsyncRelayCommand(TriggerEmergencyStopAsync, onError: HandleError);
        ToggleVacuumCommand = new AsyncRelayCommand(ToggleVacuumAsync, () => IsEnabled, HandleError);

        JogXPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dx: JogStepMm, speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogXMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dx: -JogStepMm, speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogYPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dy: JogStepMm, speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogYMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dy: -JogStepMm, speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogZPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dz: Math.Min(JogStepMm, 5.0), speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogZMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dz: -Math.Min(JogStepMm, 5.0), speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogCPlusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dc: JogAngleDeg, speedFactor: SpeedFactor), () => IsEnabled, HandleError);
        JogCMinusCommand = new AsyncRelayCommand(() => _machine.JogAsync(dc: -JogAngleDeg, speedFactor: SpeedFactor), () => IsEnabled, HandleError);

        MoveToSelectedPlacementCommand = new AsyncRelayCommand(
            MoveToSelectedPlacementAsync,
            () => IsEnabled && SelectedPlacement is not null,
            HandleError);

        RunDemoTourCommand = new AsyncRelayCommand(RunDemoTourAsync, () => IsEnabled, HandleError);
        SaveConfigCommand = new AsyncRelayCommand(SaveConfigAsync, onError: HandleError);

        AddLog($"Loaded config: {ConfigPath}");
        AddLog("Prototype ready. Click [开启使能] -> [回零] or click directly on camera viewport.");
    }

    public async Task InitializeAsync()
    {
        await TopCamera.StartStreamingAsync();
        await ToggleEnableAsync();
        await _machine.MoveToAsync(new Location(100, 75, 0, 0), SpeedFactor);
        AddLog("Moved simulated camera above Demo PCB center (100, 75).");
    }

    public async Task HandleClickToMoveAsync(double dxMm, double dyMm)
    {
        if (!IsEnabled)
        {
            StatusMessage = "请先开启机台使能 (Enable) 后再移动";
            return;
        }

        try
        {
            await _machine.JogAsync(dx: dxMm, dy: dyMm, speedFactor: SpeedFactor);
        }
        catch (Exception ex)
        {
            HandleError(ex);
        }
    }

    private async Task ToggleEnableAsync()
    {
        bool target = !IsEnabled;
        await _machine.SetEnabledAsync(target);
        IsEnabled = _machine.IsEnabled;
        IsHomed = _machine.IsHomed;
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
        StatusMessage = IsEnabled ? "Machine Enabled" : "Machine Disabled";
    }

    private async Task TriggerEmergencyStopAsync()
    {
        _demoCts?.Cancel();
        await _machine.EmergencyStopAsync();
        IsEnabled = _machine.IsEnabled;
        IsHomed = _machine.IsHomed;
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
        StatusMessage = "EMERGENCY STOP — 机台已紧急制动";
    }

    private async Task ToggleVacuumAsync()
    {
        bool next = !IsVacuumOn;
        await _machine.DefaultHead.DefaultNozzle.SetVacuumAsync(next);
        IsVacuumOn = _machine.DefaultHead.DefaultNozzle.IsVacuumOn;
    }

    private async Task MoveToSelectedPlacementAsync()
    {
        if (SelectedPlacement is null)
        {
            return;
        }

        var safeTarget = SelectedPlacement.Location.Derive(z: 0);
        StatusMessage = $"Moving camera to {SelectedPlacement.Id} ({SelectedPlacement.PartId})...";
        await _machine.MoveToAsync(safeTarget, SpeedFactor);
        StatusMessage = $"Arrived at {SelectedPlacement.Id}";
    }

    private async Task RunDemoTourAsync()
    {
        _demoCts?.Cancel();
        _demoCts?.Dispose();
        _demoCts = new CancellationTokenSource();
        var ct = _demoCts.Token;

        AddLog("=== Starting Simulated SMT Placement Tour ===");
        StatusMessage = "Running Demo Placement Tour...";

        foreach (var placement in Placements)
        {
            ct.ThrowIfCancellationRequested();
            SelectedPlacement = placement;

            // 1. 安全高度移动到目标上方
            await _machine.MoveToAsync(placement.Location.Derive(z: 0), SpeedFactor, ct);
            if (placement.Type == PlacementType.Fiducial)
            {
                AddLog($"[Vision Sim] Fiducial {placement.Id} located at {placement.Location}.");
                await Task.Delay(250, ct);
            }
            else
            {
                // 2. 模拟 Z 轴下降贴片 -> 关闭真空 -> 抬起
                await _machine.DefaultHead.DefaultNozzle.SetVacuumAsync(true, ct);
                IsVacuumOn = true;
                await _machine.MoveToAsync(placement.Location, SpeedFactor, ct);
                await _machine.DefaultHead.DefaultNozzle.PlaceAsync(ct);
                IsVacuumOn = false;
                await _machine.MoveToAsync(placement.Location.Derive(z: 0), SpeedFactor, ct);
            }
        }

        AddLog("=== Simulated Tour Completed ===");
        StatusMessage = "Demo Tour Completed";
    }

    private async Task SaveConfigAsync()
    {
        _configuration.DefaultSpeedFactor = SpeedFactor;
        await _configStore.SaveAsync(_configuration);
        AddLog($"Configuration saved to {_configStore.ConfigFilePath}");
        StatusMessage = "配置已保存";
    }

    private void OnMachineLocationChanged(Location location)
    {
        RunOnUi(() => CurrentLocation = location);
    }

    private void OnMachineStateChanged(MachineState state)
    {
        RunOnUi(() =>
        {
            MachineState = state;
            IsEnabled = _machine.IsEnabled;
            IsHomed = _machine.IsHomed;
        });
    }

    private void AddLog(string message)
    {
        RunOnUi(() =>
        {
            Logs.Insert(0, new LogEntry(DateTime.Now.ToString("HH:mm:ss.fff"), message));
            if (Logs.Count > 200)
            {
                Logs.RemoveAt(Logs.Count - 1);
            }
        });
    }

    private void HandleError(Exception ex)
    {
        StatusMessage = $"Error: {ex.Message}";
        AddLog($"[ERROR] {ex.Message}");
    }

    private void RefreshCommandStates()
    {
        HomeCommand.NotifyCanExecuteChanged();
        ToggleVacuumCommand.NotifyCanExecuteChanged();
        JogXPlusCommand.NotifyCanExecuteChanged();
        JogXMinusCommand.NotifyCanExecuteChanged();
        JogYPlusCommand.NotifyCanExecuteChanged();
        JogYMinusCommand.NotifyCanExecuteChanged();
        JogZPlusCommand.NotifyCanExecuteChanged();
        JogZMinusCommand.NotifyCanExecuteChanged();
        JogCPlusCommand.NotifyCanExecuteChanged();
        JogCMinusCommand.NotifyCanExecuteChanged();
        MoveToSelectedPlacementCommand.NotifyCanExecuteChanged();
        RunDemoTourCommand.NotifyCanExecuteChanged();
    }

    private static void RunOnUi(Action action)
    {
        var dispatcher = Application.Current?.Dispatcher;
        if (dispatcher is null || dispatcher.CheckAccess())
        {
            action();
        }
        else
        {
            dispatcher.BeginInvoke(action);
        }
    }
}

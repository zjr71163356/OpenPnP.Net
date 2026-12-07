using System.IO.Ports;
using System.Net.Sockets;
using System.Text;
using System.Threading.Channels;

namespace OpenPnP.Motion.Drivers;

/// <summary>
/// 底层文本行通信传输抽象（屏蔽串口、TCP 与本地仿真回环差异）。
/// </summary>
public interface IGcodeTransport : IAsyncDisposable
{
    string Description { get; }
    bool IsConnected { get; }

    Task ConnectAsync(CancellationToken ct = default);
    Task DisconnectAsync();
    Task WriteLineAsync(string line, CancellationToken ct = default);
    Task<string?> ReadLineAsync(CancellationToken ct = default);
}

/// <summary>
/// 异步串口 G-code 传输（通过 BaseStream + StreamReader 规避 .NET SerialPort.DataReceived 事件拔插历史坑）。
/// </summary>
public sealed class SerialGcodeTransport : IGcodeTransport
{
    private readonly string _portName;
    private readonly int _baudRate;
    private SerialPort? _port;
    private StreamReader? _reader;
    private StreamWriter? _writer;

    public string Description => $"Serial({_portName}@{_baudRate})";
    public bool IsConnected => _port is { IsOpen: true };

    public SerialGcodeTransport(string portName, int baudRate = 115200)
    {
        _portName = portName;
        _baudRate = baudRate;
    }

    public Task ConnectAsync(CancellationToken ct = default)
    {
        if (IsConnected) return Task.CompletedTask;

        _port = new SerialPort(_portName, _baudRate, Parity.None, 8, StopBits.One)
        {
            NewLine = "\n",
            ReadTimeout = 5000,
            WriteTimeout = 5000
        };
        _port.Open();
        _reader = new StreamReader(_port.BaseStream, Encoding.ASCII, leaveOpen: true);
        _writer = new StreamWriter(_port.BaseStream, Encoding.ASCII, leaveOpen: true) { NewLine = "\n", AutoFlush = true };
        return Task.CompletedTask;
    }

    public Task DisconnectAsync()
    {
        _reader?.Dispose();
        _writer?.Dispose();
        if (_port is { IsOpen: true })
        {
            _port.Close();
        }
        _port?.Dispose();
        _reader = null;
        _writer = null;
        _port = null;
        return Task.CompletedTask;
    }

    public async Task WriteLineAsync(string line, CancellationToken ct = default)
    {
        if (_writer is null) throw new InvalidOperationException("Serial transport is not connected.");
        await _writer.WriteLineAsync(line.AsMemory(), ct).ConfigureAwait(false);
    }

    public async Task<string?> ReadLineAsync(CancellationToken ct = default)
    {
        if (_reader is null) throw new InvalidOperationException("Serial transport is not connected.");
        return await _reader.ReadLineAsync(ct).ConfigureAwait(false);
    }

    public ValueTask DisposeAsync() => new(DisconnectAsync());
}

/// <summary>
/// TCP Socket G-code 传输（适用于 Smoothieware Telnet / Klipper / 工业以太网控制器）。
/// </summary>
public sealed class TcpGcodeTransport : IGcodeTransport
{
    private readonly string _host;
    private readonly int _port;
    private TcpClient? _client;
    private StreamReader? _reader;
    private StreamWriter? _writer;

    public string Description => $"TCP({_host}:{_port})";
    public bool IsConnected => _client is { Connected: true };

    public TcpGcodeTransport(string host, int port)
    {
        _host = host;
        _port = port;
    }

    public async Task ConnectAsync(CancellationToken ct = default)
    {
        if (IsConnected) return;
        _client = new TcpClient();
        await _client.ConnectAsync(_host, _port, ct).ConfigureAwait(false);
        var stream = _client.GetStream();
        _reader = new StreamReader(stream, Encoding.ASCII, leaveOpen: true);
        _writer = new StreamWriter(stream, Encoding.ASCII, leaveOpen: true) { NewLine = "\n", AutoFlush = true };
    }

    public Task DisconnectAsync()
    {
        _reader?.Dispose();
        _writer?.Dispose();
        _client?.Dispose();
        _reader = null;
        _writer = null;
        _client = null;
        return Task.CompletedTask;
    }

    public async Task WriteLineAsync(string line, CancellationToken ct = default)
    {
        if (_writer is null) throw new InvalidOperationException("TCP transport is not connected.");
        await _writer.WriteLineAsync(line.AsMemory(), ct).ConfigureAwait(false);
    }

    public async Task<string?> ReadLineAsync(CancellationToken ct = default)
    {
        if (_reader is null) throw new InvalidOperationException("TCP transport is not connected.");
        return await _reader.ReadLineAsync(ct).ConfigureAwait(false);
    }

    public ValueTask DisposeAsync() => new(DisconnectAsync());
}

/// <summary>
/// 内存回环 G-code 控制器仿真传输：收到指令后按固件协议回复 ok / M114 坐标，支持全链路无硬件自动化联调与单元测试。
/// </summary>
public sealed class LoopbackGcodeTransport : IGcodeTransport
{
    private readonly Channel<string> _rxChannel = Channel.CreateUnbounded<string>();
    private readonly List<string> _sentHistory = [];
    private readonly object _lock = new();
    private readonly int _simulatedLatencyMs;

    public string Description => "Loopback G-code Simulator";
    public bool IsConnected { get; private set; }

    public IReadOnlyList<string> SentHistory
    {
        get { lock (_lock) return _sentHistory.ToList(); }
    }

    public LoopbackGcodeTransport(int simulatedLatencyMs = 5)
    {
        _simulatedLatencyMs = Math.Max(0, simulatedLatencyMs);
    }

    public Task ConnectAsync(CancellationToken ct = default)
    {
        IsConnected = true;
        return Task.CompletedTask;
    }

    public Task DisconnectAsync()
    {
        IsConnected = false;
        return Task.CompletedTask;
    }

    public async Task WriteLineAsync(string line, CancellationToken ct = default)
    {
        if (!IsConnected) throw new InvalidOperationException("Loopback transport is not connected.");

        lock (_lock)
        {
            _sentHistory.Add(line);
        }

        if (_simulatedLatencyMs > 0)
        {
            await Task.Delay(_simulatedLatencyMs, ct).ConfigureAwait(false);
        }

        // 模拟标准固件回复
        if (line.StartsWith("M115", StringComparison.OrdinalIgnoreCase))
        {
            await _rxChannel.Writer.WriteAsync("FIRMWARE_NAME:OpenPnP.Net-Loopback-Sim", ct).ConfigureAwait(false);
        }
        await _rxChannel.Writer.WriteAsync("ok", ct).ConfigureAwait(false);
    }

    public async Task<string?> ReadLineAsync(CancellationToken ct = default)
    {
        return await _rxChannel.Reader.ReadAsync(ct).ConfigureAwait(false);
    }

    public ValueTask DisposeAsync()
    {
        IsConnected = false;
        _rxChannel.Writer.TryComplete();
        return ValueTask.CompletedTask;
    }
}

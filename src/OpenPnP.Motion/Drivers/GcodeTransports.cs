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
/// 内存回环 G-code 控制器仿真传输：支持跟踪 G0/G28 坐标、响应 M114/M115、并支持模拟链路断开以测试自动重连。
/// </summary>
public sealed class LoopbackGcodeTransport : IGcodeTransport
{
    private static readonly System.Text.RegularExpressions.Regex AxisValueRegex =
        new(@"([XYZC])([+-]?\d+(?:\.\d+)?)", System.Text.RegularExpressions.RegexOptions.IgnoreCase | System.Text.RegularExpressions.RegexOptions.Compiled);

    private Channel<string> _rxChannel = Channel.CreateUnbounded<string>();
    private readonly List<string> _sentHistory = [];
    private readonly object _lock = new();
    private readonly int _simulatedLatencyMs;
    private double _x, _y, _z, _c;

    public string Description => "Loopback G-code Simulator";
    public bool IsConnected { get; private set; }
    public int ConnectCount { get; private set; }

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
        lock (_lock)
        {
            if (_rxChannel.Reader.Completion.IsCompleted)
            {
                _rxChannel = Channel.CreateUnbounded<string>();
            }
            IsConnected = true;
            ConnectCount++;
        }
        return Task.CompletedTask;
    }

    public Task DisconnectAsync()
    {
        lock (_lock)
        {
            IsConnected = false;
        }
        return Task.CompletedTask;
    }

    /// <summary>
    /// 模拟串口拔出或 TCP 异常断链（用于单元测试验证驱动自动重连）。
    /// </summary>
    public void SimulateDisconnect()
    {
        lock (_lock)
        {
            IsConnected = false;
            _rxChannel.Writer.TryComplete();
        }
    }

    /// <summary>
    /// 模拟下位机真实物理坐标发生偏移/丢步，供测试 M114 同步回读。
    /// </summary>
    public void SetSimulatedControllerPosition(double x, double y, double z, double c)
    {
        lock (_lock)
        {
            _x = x;
            _y = y;
            _z = z;
            _c = c;
        }
    }

    public async Task WriteLineAsync(string line, CancellationToken ct = default)
    {
        ChannelWriter<string> writer;
        lock (_lock)
        {
            if (!IsConnected) throw new IOException("Loopback transport is disconnected.");
            _sentHistory.Add(line);
            writer = _rxChannel.Writer;

            if (line.StartsWith("G28", StringComparison.OrdinalIgnoreCase))
            {
                _x = _y = _z = _c = 0;
            }
            else if (line.StartsWith("G0", StringComparison.OrdinalIgnoreCase) ||
                     line.StartsWith("G1", StringComparison.OrdinalIgnoreCase))
            {
                foreach (System.Text.RegularExpressions.Match m in AxisValueRegex.Matches(line))
                {
                    double val = double.Parse(m.Groups[2].Value, System.Globalization.CultureInfo.InvariantCulture);
                    switch (char.ToUpperInvariant(m.Groups[1].Value[0]))
                    {
                        case 'X': _x = val; break;
                        case 'Y': _y = val; break;
                        case 'Z': _z = val; break;
                        case 'C': _c = val; break;
                    }
                }
            }
        }

        if (_simulatedLatencyMs > 0)
        {
            await Task.Delay(_simulatedLatencyMs, ct).ConfigureAwait(false);
        }

        if (line.StartsWith("M115", StringComparison.OrdinalIgnoreCase))
        {
            await writer.WriteAsync("FIRMWARE_NAME:OpenPnP.Net-Loopback-Sim", ct).ConfigureAwait(false);
        }
        else if (line.StartsWith("M114", StringComparison.OrdinalIgnoreCase))
        {
            string posReply;
            lock (_lock)
            {
                posReply = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "X:{0:F3} Y:{1:F3} Z:{2:F3} C:{3:F3} Count X:0 Y:0 Z:0",
                    _x, _y, _z, _c);
            }
            await writer.WriteAsync(posReply, ct).ConfigureAwait(false);
        }

        await writer.WriteAsync("ok", ct).ConfigureAwait(false);
    }

    public async Task<string?> ReadLineAsync(CancellationToken ct = default)
    {
        ChannelReader<string> reader;
        lock (_lock)
        {
            reader = _rxChannel.Reader;
        }

        try
        {
            return await reader.ReadAsync(ct).ConfigureAwait(false);
        }
        catch (ChannelClosedException)
        {
            return null;
        }
    }

    public ValueTask DisposeAsync()
    {
        lock (_lock)
        {
            IsConnected = false;
            _rxChannel.Writer.TryComplete();
        }
        return ValueTask.CompletedTask;
    }
}

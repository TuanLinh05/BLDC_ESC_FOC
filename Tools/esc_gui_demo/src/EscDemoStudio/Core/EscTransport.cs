using System.IO.Ports;
using System.Threading.Channels;
using R3;

namespace EscDemoStudio.Core;

public sealed record PortEntry(string PortId, string Label);

public sealed record ConnectionStateEvent(bool Connected, string PortId);

public interface IEscTransport : IDisposable
{
    bool IsConnected { get; }
    bool IsMock { get; }

    Observable<ConnectionStateEvent> ConnectedChanged { get; }
    Observable<TelemetryFrame> TelemetryReceived { get; }
    Observable<FocFrame> FocReceived { get; }
    Observable<TrajectoryFrame> TrajectoryReceived { get; }
    Observable<ScopeSample> ScopeSampleReceived { get; }
    Observable<ProtocolResponse> ResponseReceived { get; }

    IReadOnlyList<PortEntry> EnumeratePorts();
    void Connect(string portId, LoadPreset load = LoadPreset.A2212Motor);
    void Disconnect();
    void SendCommand(string frame);
    void SetMockLoad(LoadPreset load);
    void SetMockVbus(double volts);
    void SetMockEncoderPresent(bool present);
    void StepMock(int dtMs);
}

public sealed class EscTransport : IEscTransport
{
    public const string MockPortId = "MOCK_SIM";

    private readonly Subject<ConnectionStateEvent> _connectedChanged = new();
    private readonly Subject<TelemetryFrame> _telemetryReceived = new();
    private readonly Subject<FocFrame> _focReceived = new();
    private readonly Subject<TrajectoryFrame> _trajectoryReceived = new();
    private readonly Subject<ScopeSample> _scopeSampleReceived = new();
    private readonly Subject<ProtocolResponse> _responseReceived = new();

    private readonly Observable<ConnectionStateEvent> _connectedSync;
    private readonly Observable<TelemetryFrame> _telemetrySync;
    private readonly Observable<FocFrame> _focSync;
    private readonly Observable<TrajectoryFrame> _trajectorySync;
    private readonly Observable<ScopeSample> _scopeSync;
    private readonly Observable<ProtocolResponse> _responseSync;

    private readonly bool _enableBackgroundLoop;
    private readonly Lock _simGate = new();
    private EscBoardSimulator? _sim;
    private SerialPort? _serial;
    private Channel<string>? _txChannel;
    private CancellationTokenSource? _sessionCts;
    private Task? _workerTask;
    private bool _isConnected;
    private bool _isMock;

    public EscTransport(bool enableBackgroundLoop = true)
    {
        _enableBackgroundLoop = enableBackgroundLoop;
        _connectedSync = _connectedChanged.Synchronize();
        _telemetrySync = _telemetryReceived.Synchronize();
        _focSync = _focReceived.Synchronize();
        _trajectorySync = _trajectoryReceived.Synchronize();
        _scopeSync = _scopeSampleReceived.Synchronize();
        _responseSync = _responseReceived.Synchronize();
    }

    public bool IsConnected => _isConnected;
    public bool IsMock => _isMock;

    public Observable<ConnectionStateEvent> ConnectedChanged => _connectedSync;
    public Observable<TelemetryFrame> TelemetryReceived => _telemetrySync;
    public Observable<FocFrame> FocReceived => _focSync;
    public Observable<TrajectoryFrame> TrajectoryReceived => _trajectorySync;
    public Observable<ScopeSample> ScopeSampleReceived => _scopeSync;
    public Observable<ProtocolResponse> ResponseReceived => _responseSync;

    public IReadOnlyList<PortEntry> EnumeratePorts()
    {
        var items = new List<PortEntry>
        {
            new(MockPortId, "MOCK_SIM (v3.9.1-foc-f401)"),
        };
        try
        {
            string[] ports = SerialPort.GetPortNames();
            Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
            foreach (string port in ports)
            {
                items.Add(new PortEntry(port, $"{port} - USB-C STM32F401"));
            }
        }
        catch (Exception)
        {
            // Serial enumeration may fail on restricted sandboxes; mock remains available.
        }
        return items;
    }

    public void Connect(string portId, LoadPreset load = LoadPreset.A2212Motor)
    {
        Disconnect();
        _sessionCts = new CancellationTokenSource();
        CancellationToken ct = _sessionCts.Token;

        _txChannel = Channel.CreateBounded<string>(new BoundedChannelOptions(256)
        {
            FullMode = BoundedChannelFullMode.Wait,
            SingleReader = true,
            SingleWriter = false,
        });

        if (string.Equals(portId, MockPortId, StringComparison.Ordinal))
        {
            lock (_simGate)
            {
                _sim = new EscBoardSimulator(load: load);
            }
            _isMock = true;
            _isConnected = true;
            _connectedChanged.OnNext(new ConnectionStateEvent(true, portId));
            EmitSimTelemetry();
            if (_enableBackgroundLoop)
            {
                _workerTask = Task.Run(() => RunMockLoopAsync(_txChannel.Reader, ct), ct);
            }
            return;
        }

        var serial = new SerialPort(portId, 115200)
        {
            ReadTimeout = 100,
            WriteTimeout = 200,
            NewLine = "\n",
            DtrEnable = true,
            RtsEnable = true,
        };
        try
        {
            serial.Open();
        }
        catch (Exception ex)
        {
            serial.Dispose();
            _sessionCts.Dispose();
            _sessionCts = null;
            _txChannel = null;
            _responseReceived.OnNext(new ProtocolResponse(false, "OPEN_ERR", [ex.Message]));
            return;
        }

        _serial = serial;
        _isMock = false;
        _isConnected = true;
        _connectedChanged.OnNext(new ConnectionStateEvent(true, portId));
        _workerTask = Task.Run(() => RunSerialLoopAsync(serial, _txChannel.Reader, ct), ct);
    }

    public void Disconnect()
    {
        if (!_isConnected && _sessionCts is null)
        {
            return;
        }

        string stopFrame = EscProtocol.BuildStop();
        if (_isMock)
        {
            lock (_simGate)
            {
                _sim?.HandleCommand(stopFrame);
            }
        }
        else if (_serial is { IsOpen: true } serial)
        {
            try
            {
                serial.Write(stopFrame);
            }
            catch (Exception)
            {
                // Ignore IO errors during shutdown.
            }
        }

        _txChannel?.Writer.TryComplete();
        _sessionCts?.Cancel();

        try
        {
            _workerTask?.Wait(TimeSpan.FromMilliseconds(250));
        }
        catch (Exception)
        {
            // Swallow cancellation/timeout during teardown.
        }

        _serial?.Close();
        _serial?.Dispose();
        _serial = null;
        _workerTask = null;
        _sessionCts?.Dispose();
        _sessionCts = null;
        _txChannel = null;
        lock (_simGate)
        {
            _sim = null;
        }

        bool wasConnected = _isConnected;
        _isConnected = false;
        _isMock = false;
        if (wasConnected)
        {
            _connectedChanged.OnNext(new ConnectionStateEvent(false, string.Empty));
        }
    }

    public void SendCommand(string frame)
    {
        if (!_isConnected)
        {
            return;
        }
        if (_isMock && !_enableBackgroundLoop)
        {
            ProcessMockCommand(frame);
            return;
        }
        _txChannel?.Writer.TryWrite(frame);
    }

    public void SetMockLoad(LoadPreset load)
    {
        lock (_simGate)
        {
            if (_sim is not null)
            {
                _sim.Load = load;
            }
        }
    }

    public void SetMockVbus(double volts)
    {
        lock (_simGate)
        {
            if (_sim is not null)
            {
                _sim.VBusV = volts;
            }
        }
    }

    public void SetMockEncoderPresent(bool present)
    {
        lock (_simGate)
        {
            if (_sim is not null)
            {
                _sim.EncPresent = present;
            }
        }
    }

    public void StepMock(int dtMs)
    {
        if (!_isMock)
        {
            return;
        }
        DrainMockCommandsSync();
        lock (_simGate)
        {
            _sim?.Step(dtMs);
        }
        EmitSimTelemetry();
    }

    private void DrainMockCommandsSync()
    {
        if (_txChannel is null)
        {
            return;
        }
        while (_txChannel.Reader.TryRead(out string? cmd))
        {
            ProcessMockCommand(cmd);
        }
    }

    private void ProcessMockCommand(string frame)
    {
        string? reply;
        IReadOnlyList<string> pending;
        lock (_simGate)
        {
            if (_sim is null)
            {
                return;
            }
            reply = _sim.HandleCommand(frame);
            pending = _sim.DrainPendingLines();
        }
        DispatchLine(reply);
        foreach (string line in pending)
        {
            DispatchLine(line);
        }
    }

    private void EmitSimTelemetry()
    {
        string? telLine;
        string? focLine;
        IReadOnlyList<string> pending;
        lock (_simGate)
        {
            if (_sim is null)
            {
                return;
            }
            pending = _sim.DrainPendingLines();
            telLine = _sim.FormatTelemetry();
            focLine = _sim.FormatFoc();
        }
        foreach (string p in pending)
        {
            DispatchLine(p);
        }
        DispatchLine(telLine);
        DispatchLine(focLine);
    }

    private async Task RunMockLoopAsync(ChannelReader<string> reader, CancellationToken ct)
    {
        using var timer = new PeriodicTimer(TimeSpan.FromMilliseconds(50));
        int hbAccumMs = 0;
        try
        {
            while (await timer.WaitForNextTickAsync(ct).ConfigureAwait(false))
            {
                while (reader.TryRead(out string? cmd))
                {
                    ProcessMockCommand(cmd);
                }

                hbAccumMs += 50;
                if (hbAccumMs >= 250)
                {
                    hbAccumMs = 0;
                    ProcessMockCommand(EscProtocol.BuildPing());
                }

                lock (_simGate)
                {
                    _sim?.Step(50);
                }
                EmitSimTelemetry();
            }
        }
        catch (OperationCanceledException)
        {
            // Clean shutdown
        }
    }

    private async Task RunSerialLoopAsync(SerialPort serial, ChannelReader<string> reader, CancellationToken ct)
    {
        using var hbTimer = new PeriodicTimer(TimeSpan.FromMilliseconds(250));
        Task writerTask = Task.Run(async () =>
        {
            try
            {
                await foreach (string cmd in reader.ReadAllAsync(ct).ConfigureAwait(false))
                {
                    if (serial.IsOpen)
                    {
                        serial.Write(cmd);
                    }
                }
            }
            catch (OperationCanceledException)
            {
            }
            catch (Exception ex)
            {
                _responseReceived.OnNext(new ProtocolResponse(false, "TX_ERR", [ex.Message]));
            }
        }, ct);

        Task hbTask = Task.Run(async () =>
        {
            try
            {
                while (await hbTimer.WaitForNextTickAsync(ct).ConfigureAwait(false))
                {
                    if (serial.IsOpen)
                    {
                        await _txChannel!.Writer.WriteAsync(EscProtocol.BuildPing(), ct).ConfigureAwait(false);
                    }
                }
            }
            catch (OperationCanceledException)
            {
            }
        }, ct);

        try
        {
            while (!ct.IsCancellationRequested && serial.IsOpen)
            {
                try
                {
                    string line = serial.ReadLine();
                    DispatchLine(line);
                }
                catch (TimeoutException)
                {
                    // Normal 100 ms read timeout
                }
            }
        }
        catch (OperationCanceledException)
        {
        }
        catch (Exception ex)
        {
            _responseReceived.OnNext(new ProtocolResponse(false, "RX_ERR", [ex.Message]));
        }
        finally
        {
            await Task.WhenAll(
                writerTask.ContinueWith(_ => { }, CancellationToken.None),
                hbTask.ContinueWith(_ => { }, CancellationToken.None)).ConfigureAwait(false);
        }
    }

    private void DispatchLine(string line)
    {
        ReadOnlySpan<char> span = line.AsSpan().Trim();
        if (span.IsEmpty)
        {
            return;
        }
        if (EscProtocol.TryParseTelemetry(span, out TelemetryFrame tel))
        {
            _telemetryReceived.OnNext(tel);
            return;
        }
        if (EscProtocol.TryParseFoc(span, out FocFrame foc))
        {
            _focReceived.OnNext(foc);
            return;
        }
        if (EscProtocol.TryParseTrajectory(span, out TrajectoryFrame trj))
        {
            _trajectoryReceived.OnNext(trj);
            return;
        }
        if (EscProtocol.TryParseScopeSample(span, out ScopeSample sample))
        {
            _scopeSampleReceived.OnNext(sample);
            return;
        }
        _responseReceived.OnNext(EscProtocol.ParseResponse(span));
    }

    public void Dispose()
    {
        Disconnect();
        _connectedChanged.Dispose();
        _telemetryReceived.Dispose();
        _focReceived.Dispose();
        _trajectoryReceived.Dispose();
        _scopeSampleReceived.Dispose();
        _responseReceived.Dispose();
    }
}

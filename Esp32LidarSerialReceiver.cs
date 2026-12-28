using System.IO.Ports;

namespace LidarSlamDemo;

internal sealed class Esp32LidarSerialReceiver : IDisposable
{
    private const int ReadTimeoutMilliseconds = 200;
    private const int WriteTimeoutMilliseconds = 500;
    private readonly SerialPort _port;
    private readonly LidarScanParser _parser;
    private readonly object _writeLock = new();
    private Thread? _reader;
    private volatile bool _stopping;

    public Esp32LidarSerialReceiver(string portName, int baudRate, int beamCount = LidarBeamSettings.Default)
    {
        _parser = new LidarScanParser(beamCount);
        _port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
        {
            Handshake = Handshake.None,
            NewLine = "\n",
            ReadTimeout = ReadTimeoutMilliseconds,
            WriteTimeout = WriteTimeoutMilliseconds
        };
        _port.ErrorReceived += OnErrorReceived;
        _parser.ScanCompleted += scan => ScanReceived?.Invoke(scan);
        _parser.ProtocolError += message => ProtocolError?.Invoke(message);
    }

    public event Action<IReadOnlyList<PointF>>? ScanReceived;
    public event Action<string>? ProtocolError;
    public event Action<Exception>? ReadError;

    public int BeamCount
    {
        get => _parser.BeamCount;
        set => _parser.BeamCount = value;
    }

    public void Start()
    {
        _port.Open();
        _reader = new Thread(ReadLoop) { IsBackground = true, Name = "Leitura ESP32" };
        _reader.Start();
    }

    public void SendCommand(string command)
    {
        lock (_writeLock)
        {
            _port.Write(command + "\n");
        }
    }

    public void Dispose()
    {
        _stopping = true;
        _reader?.Join();
        _port.ErrorReceived -= OnErrorReceived;
        if (_port.IsOpen)
        {
            _port.Close();
        }

        _port.Dispose();
    }

    // SerialPort.DataReceived exhausts the thread pool that its own reads depend on, stalling the app.
    private void ReadLoop()
    {
        var characters = new char[1024];
        while (!_stopping)
        {
            try
            {
                var count = _port.Read(characters, 0, characters.Length);
                _parser.Process(characters.AsSpan(0, count));
            }
            catch (TimeoutException)
            {
            }
            catch (Exception ex) when (
                ex is IOException or InvalidOperationException or OperationCanceledException or UnauthorizedAccessException)
            {
                if (!_stopping)
                {
                    ReadError?.Invoke(ex);
                }

                return;
            }
        }
    }

    private void OnErrorReceived(object sender, SerialErrorReceivedEventArgs e) =>
        ReadError?.Invoke(new IOException($"Erro na porta serial: {e.EventType}."));
}

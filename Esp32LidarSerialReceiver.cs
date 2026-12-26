using System.Globalization;
using System.IO.Ports;
using System.Text;

namespace LidarSlamDemo;

internal sealed class Esp32LidarSerialReceiver : IDisposable
{
    private const double MaxRangeMillimeters = 6500;
    private const int MaxLineLength = 256;
    private readonly SerialPort _port;
    private readonly StringBuilder _buffer = new();
    private readonly List<PointF> _scan = [];
    private readonly object _sync = new();
    private double? _previousAngle;
    private bool _readErrorReported;
    private bool _discardingLine;

    public Esp32LidarSerialReceiver(string portName, int baudRate)
    {
        _port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
        {
            Handshake = Handshake.None,
            NewLine = "\n"
        };
        _port.DataReceived += OnDataReceived;
        _port.ErrorReceived += OnErrorReceived;
    }

    public event Action<IReadOnlyList<PointF>>? ScanReceived;
    public event Action<string>? ProtocolError;
    public event Action<Exception>? ReadError;

    public void Start() => _port.Open();

    public void Dispose()
    {
        _port.DataReceived -= OnDataReceived;
        _port.ErrorReceived -= OnErrorReceived;
        if (_port.IsOpen)
        {
            _port.Close();
        }

        _port.Dispose();
    }

    private void OnDataReceived(object sender, SerialDataReceivedEventArgs e)
    {
        try
        {
            lock (_sync)
            {
                foreach (var character in _port.ReadExisting())
                {
                    if (character == '\n')
                    {
                        if (!_discardingLine)
                        {
                            ProcessLine(_buffer.ToString().Trim());
                        }

                        _buffer.Clear();
                        _discardingLine = false;
                    }
                    else if (_discardingLine)
                    {
                        continue;
                    }
                    else if (_buffer.Length < MaxLineLength)
                    {
                        _buffer.Append(character);
                    }
                    else
                    {
                        _buffer.Clear();
                        _discardingLine = true;
                        ProtocolError?.Invoke("linha excede 256 caracteres");
                    }
                }
            }
        }
        catch (Exception ex) when (ex is IOException or InvalidOperationException)
        {
            if (!_readErrorReported)
            {
                _readErrorReported = true;
                ReadError?.Invoke(ex);
            }
        }
    }

    private void OnErrorReceived(object sender, SerialErrorReceivedEventArgs e) =>
        ReadError?.Invoke(new IOException($"Erro na porta serial: {e.EventType}."));

    private void ProcessLine(string line)
    {
        if (line.Length == 0)
        {
            return;
        }

        var fields = line.Split([',', ':']);
        if (fields.Length != 2 ||
            !double.TryParse(fields[0].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var angle) ||
            !double.TryParse(fields[1].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var distanceMillimeters) ||
            !double.IsFinite(angle) || !double.IsFinite(distanceMillimeters) ||
            angle < 0 || angle >= 360)
        {
            ProtocolError?.Invoke($"'{line}' (esperado ângulo_graus,distância_mm ou ângulo_graus:distância_mm)");
            return;
        }

        if (_previousAngle is double previousAngle &&
            ((previousAngle > 270 && angle < 90) || (previousAngle < 90 && angle > 270)))
        {
            if (_scan.Count > 0)
            {
                ScanReceived?.Invoke(_scan.ToArray());
            }

            _scan.Clear();
        }

        _previousAngle = angle;
        if (distanceMillimeters <= 0 || distanceMillimeters > MaxRangeMillimeters)
        {
            return;
        }

        var distanceMeters = distanceMillimeters / 1000;
        var radians = angle * Math.PI / 180;
        _scan.Add(new PointF(
            (float)(distanceMeters * Math.Cos(radians)),
            (float)(distanceMeters * Math.Sin(radians))));
    }
}

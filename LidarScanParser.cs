using System.Drawing;
using System.Globalization;

namespace LidarSlamDemo;

internal sealed class LidarScanParser
{
    private const double MaxRangeMillimeters = 6500;
    private const int MaxLineLength = 256;
    private readonly System.Text.StringBuilder _buffer = new();
    private readonly List<PointF> _scan = [];
    private double? _previousAngle;
    private bool _discardingLine;

    public event Action<IReadOnlyList<PointF>>? ScanCompleted;
    public event Action<string>? ProtocolError;

    public void Process(ReadOnlySpan<char> characters)
    {
        foreach (var character in characters)
        {
            ProcessCharacter(character);
        }
    }

    private void ProcessCharacter(char character)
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
            return;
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
                ScanCompleted?.Invoke(_scan.ToArray());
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

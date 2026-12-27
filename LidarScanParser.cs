using System.Drawing;
using System.Globalization;

namespace LidarSlamDemo;

internal sealed class LidarScanParser
{
    private const double MaxRangeMillimeters = 6500;
    private const int MaxLineLength = 256;
    private readonly char[] _lineBuffer = new char[MaxLineLength];
    private readonly List<PointF> _scan = new(360);
    private int _lineLength;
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
                ProcessLine(_lineBuffer.AsSpan(0, _lineLength).Trim());
            }

            _lineLength = 0;
            _discardingLine = false;
        }
        else if (_discardingLine)
        {
            return;
        }
        else if (_lineLength < MaxLineLength)
        {
            _lineBuffer[_lineLength++] = character;
        }
        else
        {
            _lineLength = 0;
            _discardingLine = true;
            ProtocolError?.Invoke("linha excede 256 caracteres");
        }
    }

    private void ProcessLine(ReadOnlySpan<char> line)
    {
        if (line.IsEmpty)
        {
            return;
        }

        var separator = line.IndexOfAny(',', ':');
        if (separator < 0 ||
            line[(separator + 1)..].IndexOfAny(',', ':') >= 0 ||
            !double.TryParse(line[..separator].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var angle) ||
            !double.TryParse(line[(separator + 1)..].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var distanceMillimeters) ||
            !double.IsFinite(angle) || !double.IsFinite(distanceMillimeters) ||
            angle < 0 || angle >= 360)
        {
            ProtocolError?.Invoke($"'{line.ToString()}' (esperado ângulo_graus,distância_mm ou ângulo_graus:distância_mm)");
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

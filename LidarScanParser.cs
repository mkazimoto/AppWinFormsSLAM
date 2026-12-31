using System.Drawing;
using System.Globalization;

namespace LidarSlamDemo;

internal sealed class LidarScanParser
{
    private const double MaxRangeMillimeters = 6500;
    private const int MaxLineLength = 256;
    private readonly char[] _lineBuffer = new char[MaxLineLength];
    private readonly PointF[] _scanPoints = new PointF[LidarBeamSettings.MaxBeamCount];
    private readonly double[] _scanErrors = new double[LidarBeamSettings.MaxBeamCount];
    private readonly bool[] _scanHasPoint = new bool[LidarBeamSettings.MaxBeamCount];
    private int _lineLength;
    private double? _previousAngle;
    private int _scanDirection;
    private bool _discardingLine;
    private bool _waitingForScanBoundary;
    private int _scanBeamCount;
    private int _scanPointCount;
    private volatile int _beamCount;

    public LidarScanParser(int beamCount = LidarBeamSettings.Default)
    {
        LidarBeamSettings.Validate(beamCount);
        _beamCount = beamCount;
        _scanBeamCount = beamCount;
    }

    public event Action<IReadOnlyList<PointF>>? ScanCompleted;
    public event Action<string>? ProtocolError;

    public int BeamCount
    {
        get => _beamCount;
        set
        {
            LidarBeamSettings.Validate(value);
            _beamCount = value;
        }
    }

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

        var requestedBeamCount = _beamCount;
        if (requestedBeamCount != _scanBeamCount)
        {
            ClearScan();
            _scanBeamCount = requestedBeamCount;
            _waitingForScanBoundary = _previousAngle is not null;
        }

        if (_previousAngle is double previousAngle)
        {
            if (IsScanBoundary(previousAngle, angle))
            {
                if (!_waitingForScanBoundary)
                {
                    EmitScan();
                }

                ClearScan();
                _waitingForScanBoundary = false;
            }
            else if (angle != previousAngle)
            {
                _scanDirection = angle > previousAngle ? 1 : -1;
            }
        }

        _previousAngle = angle;
        if (_waitingForScanBoundary || distanceMillimeters <= 0 || distanceMillimeters > MaxRangeMillimeters)
        {
            return;
        }

        AddScanPoint(angle, distanceMillimeters / 1000);
    }

    // Lost samples can skip the 0°/360° region, so a reversal against the revolution direction also closes the scan.
    private bool IsScanBoundary(double previousAngle, double angle) =>
        (_scanDirection > 0 && angle < previousAngle) ||
        (_scanDirection < 0 && angle > previousAngle) ||
        (previousAngle > 270 && angle < 90) ||
        (previousAngle < 90 && angle > 270);

    private void AddScanPoint(double angle, double distanceMeters)
    {
        var beam = (int)Math.Round(angle * _scanBeamCount / 360.0, MidpointRounding.AwayFromZero);
        if (beam >= _scanBeamCount)
        {
            beam = 0;
        }

        var centerAngle = beam * 360.0 / _scanBeamCount;
        var error = Math.Abs(Math.IEEERemainder(angle - centerAngle, 360));
        if (_scanHasPoint[beam])
        {
            if (error >= _scanErrors[beam])
            {
                return;
            }
        }
        else
        {
            _scanHasPoint[beam] = true;
            _scanPointCount++;
        }

        _scanErrors[beam] = error;
        var radians = angle * Math.PI / 180;
        _scanPoints[beam] = new PointF(
            (float)(distanceMeters * Math.Cos(radians)),
            (float)(distanceMeters * Math.Sin(radians)));
    }

    private void EmitScan()
    {
        if (_scanPointCount == 0)
        {
            return;
        }

        var scan = new PointF[_scanPointCount];
        var index = 0;
        for (var beam = 0; beam < _scanBeamCount; beam++)
        {
            if (_scanHasPoint[beam])
            {
                scan[index++] = _scanPoints[beam];
            }
        }

        ScanCompleted?.Invoke(scan);
    }

    private void ClearScan()
    {
        Array.Clear(_scanHasPoint);
        _scanPointCount = 0;
    }
}

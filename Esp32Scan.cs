using System.Drawing;

namespace LidarSlamDemo;

internal sealed class Esp32Scan
{
    private const int BeamCount = 180;
    private const double DegreesPerBeam = 360.0 / BeamCount;
    private readonly Sample?[] _samples = new Sample?[BeamCount];

    public void Add(double angle, double distanceMillimeters)
    {
        var index = (int)(angle / DegreesPerBeam);
        var offset = Math.Abs(angle - (index + 0.5) * DegreesPerBeam);
        var current = _samples[index];
        if (current is Sample sample &&
            (sample.Offset < offset || (sample.Offset == offset && sample.Angle <= angle)))
        {
            return;
        }

        var distanceMeters = distanceMillimeters / 1000;
        var radians = angle * Math.PI / 180;
        _samples[index] = new Sample(angle, offset, new PointF(
            (float)(distanceMeters * Math.Cos(radians)),
            (float)(distanceMeters * Math.Sin(radians))));
    }

    public PointF[] Take()
    {
        var points = new List<PointF>(BeamCount);
        foreach (var sample in _samples)
        {
            if (sample is Sample value)
            {
                points.Add(value.Point);
            }
        }

        Array.Clear(_samples);
        return points.ToArray();
    }

    private readonly record struct Sample(double Angle, double Offset, PointF Point);
}

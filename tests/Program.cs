using System.Drawing;
using LidarSlamDemo;

static PointF Rotate(double x, double y, double angle) =>
    new((float)(x * Math.Cos(angle) - y * Math.Sin(angle)),
        (float)(x * Math.Sin(angle) + y * Math.Cos(angle)));

static void VerifyCorner(double degrees)
{
    var angle = degrees * Math.PI / 180;
    var points = new List<PointF>();
    for (var i = 0; i <= 30; i++)
    {
        var distance = i * 0.05;
        points.Add(Rotate(distance, 0, angle));
        points.Add(Rotate(0, distance, angle));
    }

    if (!WallAlignment.TryFindRotation(points, out var rotation) ||
        Math.Abs(Math.Sin(2 * (angle + rotation))) > Math.Sin(2 * Math.PI / 180) ||
        Math.Abs(rotation) > Math.PI / 4)
    {
        throw new Exception($"Corner at {degrees} degrees was not aligned: {rotation * 180 / Math.PI:F2} degrees.");
    }
}

VerifyCorner(0);
VerifyCorner(27);
VerifyCorner(-32);
VerifyCorner(89);

var oneWall = Enumerable.Range(0, 40).Select(i => Rotate(i * 0.05, 0, 0.3)).ToArray();
if (WallAlignment.TryFindRotation(oneWall, out _))
{
    throw new Exception("A single wall must not trigger alignment.");
}

var nonOrthogonal = Enumerable.Range(0, 31)
    .SelectMany(i => new[] { Rotate(i * 0.05, 0, 0), Rotate(i * 0.05, 0, Math.PI / 3) })
    .ToArray();
if (WallAlignment.TryFindRotation(nonOrthogonal, out _))
{
    throw new Exception("A non-orthogonal corner must not trigger alignment.");
}

var separatedWalls = Enumerable.Range(0, 30)
    .SelectMany(i => new[] { Rotate(i * 0.05, 0, 0.3), Rotate(3, 3 + i * 0.05, 0.3) })
    .ToArray();
if (WallAlignment.TryFindRotation(separatedWalls, out _))
{
    throw new Exception("Perpendicular walls without a nearby intersection must not trigger alignment.");
}

var random = new Random(41);
var noisyCorner = Enumerable.Range(0, 41)
    .SelectMany(i => new[]
    {
        Rotate(i * 0.05, (random.NextDouble() - 0.5) * 0.02, 0.4),
        Rotate((random.NextDouble() - 0.5) * 0.02, i * 0.05, 0.4)
    }).ToArray();
if (!WallAlignment.TryFindRotation(noisyCorner, out var noisyRotation) ||
    Math.Abs(noisyRotation + 0.4) > 2 * Math.PI / 180)
{
    throw new Exception("A noisy corner must be aligned.");
}

var simulator = new SlamSimulator();
foreach (var map in Enum.GetValues<SimulatedMap>())
{
    simulator.LoadMap(map);
    var found = WallAlignment.TryFindRotation(simulator.MapPoints, out var rotation);
    for (var i = 0; i < 15 && !found; i++)
    {
        simulator.Step();
        found = WallAlignment.TryFindRotation(simulator.MapPoints, out rotation);
    }

    if (!found || Math.Abs(rotation) > 5 * Math.PI / 180)
    {
        throw new Exception($"Simulated map {map} was not aligned: {rotation * 180 / Math.PI:F2} degrees.");
    }
}

var usbScan = new Esp32Scan();
for (var angle = 359.5; angle >= 0; angle -= 0.5)
{
    usbScan.Add(angle, 1000);
}

var beams = usbScan.Take();
if (beams.Length != 180)
{
    throw new Exception($"A complete USB scan must contain 180 beams, not {beams.Length}.");
}

for (var i = 0; i < beams.Length; i++)
{
    var actualAngle = Math.Atan2(beams[i].Y, beams[i].X) * 180 / Math.PI;
    if (actualAngle < 0)
    {
        actualAngle += 360;
    }

    if (Math.Abs(actualAngle - (i * 2 + 1)) > 0.001)
    {
        throw new Exception($"USB beam {i} has angle {actualAngle}, not {i * 2 + 1}.");
    }
}

usbScan.Add(0.1, 2000);
usbScan.Add(1, 1700);
usbScan.Add(1.9, 3000);
usbScan.Add(359.9, 1000);
beams = usbScan.Take();
if (beams.Length != 2 || Math.Abs(beams[0].X - 1.7 * Math.Cos(Math.PI / 180)) > 0.0001 ||
    Math.Abs(beams[0].Y - 1.7 * Math.Sin(Math.PI / 180)) > 0.0001 || beams[1].Y >= 0 ||
    usbScan.Take().Length != 0)
{
    throw new Exception("USB scans must select the closest reading per sector and clear between scans.");
}

Console.WriteLine("Wall alignment and USB scan checks passed.");

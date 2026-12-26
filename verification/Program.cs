using System.Drawing;
using LidarSlamDemo;

static PointF Rotate(double x, double y, double angle) =>
    new((float)(x * Math.Cos(angle) - y * Math.Sin(angle)),
        (float)(x * Math.Sin(angle) + y * Math.Cos(angle)));

static PointF[] Corner(double angle) =>
    Enumerable.Range(0, 41)
        .SelectMany(i => new[] { Rotate(1 + i * 0.05, 1, angle), Rotate(1, 1 + i * 0.05, angle) })
        .ToArray();

static PointF[] RoomScan(double heading)
{
    var points = new List<PointF>();
    for (var degrees = 0; degrees < 360; degrees++)
    {
        var localAngle = degrees * Math.PI / 180;
        var x = Math.Cos(localAngle + heading);
        var y = Math.Sin(localAngle + heading);
        var distanceX = (x > 0 ? 2 : -4) / x;
        var distanceY = (y > 0 ? 1.5 : -2.5) / y;
        var distance = Math.Min(distanceX, distanceY);
        points.Add(new PointF((float)(distance * Math.Cos(localAngle)), (float)(distance * Math.Sin(localAngle))));
    }

    return points.ToArray();
}

static void Require(bool condition, string message)
{
    if (!condition)
    {
        throw new Exception(message);
    }
}

foreach (var degrees in new[] { 0d, 27, -32, 89 })
{
    var angle = degrees * Math.PI / 180;
    Require(InitialWallAlignment.TryFindRotation(Corner(angle), out var rotation),
        $"Corner at {degrees}° was not detected.");
    Require(Math.Abs(Math.Sin(2 * (angle + rotation))) <= Math.Sin(2 * Math.PI / 180),
        $"Corner at {degrees}° was not aligned.");
}

var singleWall = Enumerable.Range(0, 41).Select(i => Rotate(1 + i * 0.05, 1, 0.3)).ToArray();
var nonOrthogonal = Enumerable.Range(0, 41)
    .SelectMany(i => new[] { Rotate(i * 0.05, 0, 0), Rotate(i * 0.05, 0, Math.PI / 3) }).ToArray();
var separatedWalls = Enumerable.Range(0, 41)
    .SelectMany(i => new[] { Rotate(i * 0.05, 0, 0.3), Rotate(3, 3 + i * 0.05, 0.3) }).ToArray();
Require(!InitialWallAlignment.TryFindRotation(singleWall, out _), "A single wall is not a corner.");
Require(!InitialWallAlignment.TryFindRotation(nonOrthogonal, out _), "A 60° corner is not a right angle.");
Require(!InitialWallAlignment.TryFindRotation(separatedWalls, out _), "Separated walls are not a corner.");

var random = new Random(41);
var noisyCorner = Enumerable.Range(0, 41)
    .SelectMany(i => new[]
    {
        Rotate(1 + i * 0.05, 1 + (random.NextDouble() - 0.5) * 0.02, 0.4),
        Rotate(1 + (random.NextDouble() - 0.5) * 0.02, 1 + i * 0.05, 0.4)
    }).ToArray();
Require(InitialWallAlignment.TryFindRotation(noisyCorner, out var noisyRotation) &&
    Math.Abs(noisyRotation + 0.4) < 2 * Math.PI / 180, "A noisy corner must be aligned.");

var simulator = new SlamSimulator();
simulator.BeginExternalMapping();
simulator.AddExternalScan(singleWall);
Require(simulator.IsAwaitingInitialAlignment && simulator.ScanCount == 0 &&
    simulator.MapPoints.Count == 0 && simulator.CurrentScan.Count == singleWall.Length,
    "A scan without a corner must not initialize the map.");
simulator.AddExternalScan(Corner(27 * Math.PI / 180));
Require(!simulator.IsAwaitingInitialAlignment && simulator.ScanCount == 1 &&
    simulator.MapPoints.Count > 0 && Math.Abs(simulator.EstimatedPose.Theta - 117 * Math.PI / 180) < Math.PI / 180,
    "The first valid corner must initialize the map and robot heading together.");
simulator.BeginExternalMapping();
var roomScan = RoomScan(27 * Math.PI / 180);
simulator.AddExternalScan(roomScan);
Require(!simulator.IsAwaitingInitialAlignment &&
    Math.Abs(simulator.EstimatedPose.Theta - 63 * Math.PI / 180) < 2 * Math.PI / 180,
    "An ordered room scan must determine the sensor heading relative to the walls.");
Require(simulator.CurrentScan.Zip(roomScan).All(pair =>
    pair.First.X == pair.Second.X && pair.First.Y == -pair.Second.Y),
    "The sensor scan must be reflected to match the mirrored map and robot pose.");
Require(simulator.MapPoints.Count(point => Math.Abs(point.X - 1.5) < 0.051 ||
    Math.Abs(point.X + 2.5) < 0.051 || Math.Abs(point.Y - 2) < 0.051 ||
    Math.Abs(point.Y + 4) < 0.051) > simulator.MapPoints.Count * 0.9,
    "The room walls must be rotated and then reflected vertically.");
Require(simulator.MapPoints.Any(point => Math.Abs(point.Y - 2) < 0.051) &&
    simulator.MapPoints.Any(point => Math.Abs(point.Y + 4) < 0.051),
    "The top and bottom walls must exchange positions.");
simulator.AddExternalScan(RoomScan(27 * Math.PI / 180));
Require(simulator.ScanCount == 2 && double.IsFinite(simulator.LastMatchError) &&
    Math.Abs(simulator.EstimatedPose.Theta - 63 * Math.PI / 180) < 2 * Math.PI / 180,
    "Subsequent scans must retain the initialized frame.");
var scanCount = simulator.ScanCount;
foreach (var heading in new[] { 28.2, 31.7, 37.2, 48.8, 61.2, 88.6, 105.0 })
{
    simulator.AddExternalScan(RoomScan(heading * Math.PI / 180));
    var expected = (90 - heading) * Math.PI / 180;
    var difference = Math.Atan2(Math.Sin(simulator.EstimatedPose.Theta - expected),
        Math.Cos(simulator.EstimatedPose.Theta - expected));
    Require(Math.Abs(difference) < Math.PI / 180,
        $"Heading {heading}° must remain aligned, got {simulator.EstimatedPose.Theta * 180 / Math.PI:F2}°.");
}
Require(simulator.ScanCount == scanCount + 7 &&
    simulator.MapPoints.Count(point => Math.Abs(point.X - 1.5) < 0.1 ||
        Math.Abs(point.X + 2.5) < 0.1 || Math.Abs(point.Y - 2) < 0.1 ||
        Math.Abs(point.Y + 4) < 0.1) > simulator.MapPoints.Count * 0.9,
    "Successive rotated scans must not tilt the mapped walls.");
var partialScan = RoomScan(105 * Math.PI / 180).Take(20).ToArray();
Require(!InitialWallAlignment.TryFindRotation(partialScan, out _),
    "The partial scan must not contain a detectable corner.");
simulator.AddExternalScan(partialScan);
Require(simulator.ScanCount == scanCount + 8 && double.IsFinite(simulator.LastMatchError),
    "Mapping must continue when a scan does not contain a corner.");
simulator.BeginExternalMapping();
Require(simulator.IsAwaitingInitialAlignment && simulator.ScanCount == 0 && simulator.MapPoints.Count == 0,
    "Starting a new USB mapping session must reset the alignment.");
simulator.Reset();
Require(!simulator.IsAwaitingInitialAlignment, "Resetting the simulator must leave USB initialization.");
foreach (var map in Enum.GetValues<SimulatedMap>())
{
    simulator.LoadMap(map);
    simulator.Step();
    Require(simulator.ScanCount == 2 && simulator.MapPoints.Count > 0 && !simulator.IsAwaitingInitialAlignment,
        $"Simulation mapping must continue normally for {map}.");
}

Console.WriteLine("Initial alignment checks passed.");

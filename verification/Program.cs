using System.Drawing;
using System.Reflection;
using System.Text.Json;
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

// Walls lying on a bin edge are split in half when straight, so a tilted line used to score higher.
foreach (var degrees in new[] { 7d, 23, 38, 61 })
{
    var noise = new Random(5);
    var heading = degrees * Math.PI / 180;
    var smallRoom = Enumerable.Range(0, 360).Select(ray =>
    {
        var local = ray * Math.PI / 180;
        var x = Math.Cos(local + heading);
        var y = Math.Sin(local + heading);
        var distance = Math.Min((x > 0 ? 0.92 : -2.2) / x, (y > 0 ? 0.44 : -1.72) / y) +
            (noise.NextDouble() - 0.5) * 0.03;
        return new PointF((float)(distance * Math.Cos(local)), (float)(distance * Math.Sin(local)));
    }).ToArray();
    Require(InitialWallAlignment.TryFindRotation(smallRoom, out var rotation), $"Small room at {degrees}° was not detected.");
    var tilt = Math.IEEERemainder(rotation - heading, Math.PI / 2) * 180 / Math.PI;
    Require(Math.Abs(tilt) < 1, $"Small room at {degrees}° was left tilted by {tilt:F1}°.");
}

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
var poseBeforeAmbiguousScan = simulator.EstimatedPose;
var mapBeforeAmbiguousScan = simulator.MapPoints.ToArray();
var countBeforeLocate = simulator.ScanCount;
var pendingFix = simulator.LocateScan(RoomScan(61 * Math.PI / 180));
Require(pendingFix.Found && simulator.ScanCount == countBeforeLocate &&
    simulator.EstimatedPose == poseBeforeAmbiguousScan &&
    simulator.MapPoints.SequenceEqual(mapBeforeAmbiguousScan),
    "Locating a scan must not change the simulator, because it runs off the UI thread.");
simulator.AddExternalScan(partialScan);
Require(simulator.IsLocalizationLost && simulator.ScanCount == scanCount + 7 &&
    simulator.EstimatedPose == poseBeforeAmbiguousScan &&
    simulator.MapPoints.SequenceEqual(mapBeforeAmbiguousScan),
    "A single straight wall is ambiguous and must not change the pose or the map.");
simulator.AddExternalScan(RoomScan(105 * Math.PI / 180));
Require(!simulator.IsLocalizationLost && simulator.ScanCount == scanCount + 8,
    "Localization must recover with the next reliable scan.");

// Physical displacement (x, 0) appears as (0, x) on the map.
static PointF[] MovedRoomScan(double x, double heading) => Enumerable.Range(0, 360).Select(degrees =>
{
    var local = degrees * Math.PI / 180;
    var c = Math.Cos(local + heading);
    var s = Math.Sin(local + heading);
    var distance = Math.Min(((c > 0 ? 2 : -4) - x) / c, (s > 0 ? 1.5 : -2.5) / s);
    return new PointF((float)(distance * Math.Cos(local)), (float)(distance * Math.Sin(local)));
}).ToArray();

static double AngleError(double actual, double expected) =>
    Math.Abs(Math.IEEERemainder(actual - expected, 2 * Math.PI));

foreach (var (move, heading) in new[] { (0.3, 57d), (0.8, 27d), (0.8, 140d) })
{
    simulator.BeginExternalMapping();
    simulator.AddExternalScan(roomScan);
    var walls = simulator.MapPoints.ToArray();
    simulator.AddExternalScan(MovedRoomScan(move, heading * Math.PI / 180));
    var moved = simulator.EstimatedPose;
    Require(!simulator.IsLocalizationLost && Math.Abs(moved.X) < 0.05 && Math.Abs(moved.Y - move) < 0.05 &&
        AngleError(moved.Theta, (90 - heading) * Math.PI / 180) < Math.PI / 180,
        $"The robot must adapt to a {move} m move at {heading}°, got {moved}.");
    Require(simulator.MapPoints.All(IsRoomWall) && simulator.MapPoints.Count < walls.Length + 30,
        "A relocated robot must keep mapped walls in place without thickening them.");
}

// Most of the view is blocked by an object that does not line up with the walls.
var blocked = MovedRoomScan(0, 27 * Math.PI / 180);
for (var degrees = 0; degrees < 200; degrees++)
{
    var point = Rotate(0.8, (degrees % 100 - 50) * 0.012, degrees < 100 ? 0.9 : 2.4);
    blocked[degrees] = point;
}

simulator.BeginExternalMapping();
simulator.AddExternalScan(roomScan);
var mapBeforeObject = simulator.MapPoints.ToArray();
for (var i = 0; i < 4; i++)
{
    simulator.AddExternalScan(blocked);
}

Require(simulator.IsLocalizationLost && simulator.MapPoints.SequenceEqual(mapBeforeObject),
    "An unreliable scan must never rotate, add or erase walls.");
simulator.BeginExternalMapping();
var detailedScan = Corner(0).Concat(new[] { new PointF(3, 2), new PointF(3.025f, 2) }).ToArray();
simulator.AddExternalScan(detailedScan);
var detailCells = simulator.CurrentScan.TakeLast(2).Select(point =>
{
    var theta = simulator.EstimatedPose.Theta;
    var x = Math.Cos(theta) * point.X - Math.Sin(theta) * point.Y;
    var y = Math.Sin(theta) * point.X + Math.Cos(theta) * point.Y;
    return new PointF(
        (float)(SlamSimulator.GridOriginX + Math.Round((x - SlamSimulator.GridOriginX) / SlamSimulator.GridResolution) * SlamSimulator.GridResolution),
        (float)(SlamSimulator.GridOriginY + Math.Round((y - SlamSimulator.GridOriginY) / SlamSimulator.GridResolution) * SlamSimulator.GridResolution));
}).ToArray();
Require(detailCells[0] != detailCells[1] && detailCells.All(simulator.MapPoints.Contains),
    "Measurements 2.5 cm apart must occupy distinct map cells.");

// A wall first defined by distant beams is refined when closer, more precise beams measure it.
var correctionSimulator = new SlamSimulator();
correctionSimulator.BeginExternalMapping();
var addScanToMap = typeof(SlamSimulator).GetMethod("AddScanToMap", BindingFlags.Instance | BindingFlags.NonPublic)
    ?? throw new Exception("The map scanner is unavailable.");
var distantWall = Enumerable.Range(0, 21).Select(i => new PointF(2.03f, -0.5f + i * 0.05f)).ToArray();
for (var i = 0; i < 3; i++)
{
    addScanToMap.Invoke(correctionSimulator, [distantWall, new Pose2D(0, 0, 0)]);
}

Require(correctionSimulator.WallPoints.Count > 0 &&
    correctionSimulator.WallPoints.All(point => Math.Abs(point.X - 2.025f) < 0.001f),
    "Distant beams must define the wall where they measured it.");
var nearWall = Enumerable.Range(0, 21).Select(i => new PointF(1f, -0.5f + i * 0.05f)).ToArray();
addScanToMap.Invoke(correctionSimulator, [nearWall, new Pose2D(1, 0, 0)]);
Require(correctionSimulator.WallPoints.Count > 0 &&
    correctionSimulator.WallPoints.All(point => Math.Abs(point.X - 2f) < 0.001f),
    "Closer beams must correct a wall defined by distant beams.");
addScanToMap.Invoke(correctionSimulator, [distantWall, new Pose2D(0, 0, 0)]);
Require(correctionSimulator.WallPoints.All(point => Math.Abs(point.X - 2f) < 0.001f),
    "A distant beam must not move a wall already corrected by closer beams.");

simulator.BeginExternalMapping();
Require(simulator.IsAwaitingInitialAlignment && simulator.ScanCount == 0 && simulator.MapPoints.Count == 0,
    "Starting a new USB mapping session must reset the alignment.");
simulator.Reset();
Require(!simulator.IsAwaitingInitialAlignment, "Resetting the simulator must leave USB initialization.");
foreach (var map in Enum.GetValues<SimulatedMap>())
{
    var mapSimulator = map is SimulatedMap.TwoRooms or SimulatedMap.OpenRoom or SimulatedMap.IslandRoom
        ? simulator
        : new SlamSimulator();
    mapSimulator.LoadMap(map);
    mapSimulator.Step();
    Require(mapSimulator.ScanCount == 2 && mapSimulator.MapPoints.Count > 0 && !mapSimulator.IsAwaitingInitialAlignment,
        $"Simulation mapping must continue normally for {map}.");
}
for (var i = 0; i < 15; i++)
{
    simulator.Step();
}
Require(simulator.ScanCount == 17 && double.IsFinite(simulator.LastMatchError),
    "Repeated simulated scans must remain usable with the finer grid.");
simulator.LoadMap(SimulatedMap.TwoRooms);
var preservedWalls = simulator.MapPoints.ToArray();
var truePoseField = typeof(SlamSimulator).GetField("_truePose", BindingFlags.Instance | BindingFlags.NonPublic)
    ?? throw new Exception("The simulated true pose is unavailable.");
for (var i = 0; i < 100; i++)
{
    simulator.Step();
    var truePose = (Pose2D)truePoseField.GetValue(simulator)!;
    var headingError = Math.Abs(Math.Atan2(
        Math.Sin(simulator.EstimatedPose.Theta - truePose.Theta),
        Math.Cos(simulator.EstimatedPose.Theta - truePose.Theta)));
    Require(!simulator.IsLocalizationLost && headingError < 1.5 * Math.PI / 180,
        $"The simulator must localize the robot against the static map without rotating it: step {i}, " +
        $"lost={simulator.IsLocalizationLost}, heading error={headingError * 180 / Math.PI:F2}°.");
}
Require(preservedWalls.All(point => simulator.MapPoints.Contains(point) ||
        simulator.MapPoints.Any(current =>
            Math.Abs(current.X - point.X) <= 0.13 && Math.Abs(current.Y - point.Y) <= 0.13)),
    "Closer beams may only refine mapped walls within their measurement error.");

// A temporary obstacle is confirmed while present, then removed by free beams after it moves away.
static PointF MapToSensor(PointF mapPoint, Pose2D pose)
{
    var dx = mapPoint.X - pose.X;
    var dy = mapPoint.Y - pose.Y;
    var c = Math.Cos(pose.Theta);
    var s = Math.Sin(pose.Theta);
    return new PointF(
        (float)(c * dx + s * dy),
        (float)(s * dx - c * dy));
}

static bool NearPoint(PointF point, PointF center, double radius) =>
    Math.Sqrt(Math.Pow(point.X - center.X, 2) + Math.Pow(point.Y - center.Y, 2)) <= radius;

static bool IsRoomWall(PointF point) =>
    Math.Abs(point.X - 1.5) < 0.06 || Math.Abs(point.X + 2.5) < 0.06 ||
    Math.Abs(point.Y - 2) < 0.06 || Math.Abs(point.Y + 4) < 0.06;

simulator.BeginExternalMapping();
simulator.AddExternalScan(roomScan);
Require(simulator.WallPoints.Count == 0 && simulator.TemporaryPoints.Count == simulator.MapPoints.Count &&
    simulator.TemporaryPoints.Count > 0,
    "The first scan must classify mapped cells as temporary obstacles.");
var temporaryCenter = new PointF(0.7f, 0.9f);
var temporaryMapPoints = Enumerable.Range(0, 12)
    .Select(i =>
    {
        var angle = i * Math.PI * 2 / 12;
        return new PointF(
            (float)(temporaryCenter.X + 0.12 * Math.Cos(angle)),
            (float)(temporaryCenter.Y + 0.12 * Math.Sin(angle)));
    })
    .ToArray();
var initialPose = simulator.EstimatedPose;
var scanWithTemporary = roomScan
    .Concat(temporaryMapPoints.Select(point => MapToSensor(point, initialPose)))
    .ToArray();
for (var i = 0; i < 6; i++)
{
    simulator.AddExternalScan(scanWithTemporary);
    Require(!simulator.IsLocalizationLost, "A temporary obstacle inside the room must not break localization.");
}

var wallsBeforeRemoval = simulator.WallPoints.Where(IsRoomWall).ToArray();
Require(wallsBeforeRemoval.Length > 0, "Repeated scans must confirm the room walls.");
Require(simulator.MapPoints.Any(point => NearPoint(point, temporaryCenter, 0.2)),
    "The temporary obstacle must be mapped while it is present.");
for (var i = 0; i < 12; i++)
{
    simulator.AddExternalScan(RoomScan((27 + i * 1.7) * Math.PI / 180));
    Require(!simulator.IsLocalizationLost, "Removing a temporary obstacle must not break localization.");
}

Require(simulator.MapPoints.All(point => !NearPoint(point, temporaryCenter, 0.2)) &&
    simulator.RemovedObstacleCells > 0,
    "A temporary obstacle that moved away must be removed from the map.");
Require(wallsBeforeRemoval.All(simulator.MapPoints.Contains) &&
    wallsBeforeRemoval.All(simulator.WallPoints.Contains),
    "Removing a temporary obstacle must not erase fixed walls.");

var testDirectory = Path.Combine(Path.GetTempPath(), $"lidar-map-check-{Guid.NewGuid():N}");
Directory.CreateDirectory(testDirectory);
try
{
    const int oldWidth = 281;
    var oldCells = new[] { 0, oldWidth - 1, 120 * oldWidth + 140, 240 * oldWidth, 241 * oldWidth - 1 };
    var legacyMap = new SavedMap
    {
        Version = 1,
        Environment = SimulatedMap.TwoRooms,
        Pose = new Pose2D(0, 0, 0),
        WallCells = oldCells,
        LaserCells = oldCells,
        Scan = [],
        ScanCount = 1,
        MatchError = null
    };
    var path = Path.Combine(testDirectory, "dois-comodos.json");
    File.WriteAllText(path, JsonSerializer.Serialize(legacyMap));
    var storage = new MapStorage(testDirectory);
    var upgraded = storage.Load(SimulatedMap.TwoRooms)
        ?? throw new Exception("The legacy map was not loaded.");
    var expectedWalls = oldCells.Select(index =>
        index / oldWidth * 2 * SlamSimulator.GridWidth + index % oldWidth * 2).ToArray();
    Require(upgraded.Version == MapStorage.CurrentVersion && upgraded.WallCells.SequenceEqual(expectedWalls) &&
        upgraded.TemporaryCells.Length == 0,
        "Legacy wall cells must retain their coordinates.");
    Require(upgraded.LaserCells.Length == 13 && upgraded.LaserCells.Distinct().Count() == 13 &&
        upgraded.LaserCells.All(index => index >= 0 && index < SlamSimulator.GridWidth * SlamSimulator.GridHeight) &&
        expectedWalls.All(upgraded.LaserCells.Contains),
        "Legacy free cells must cover the original area, including at the grid edges.");
    simulator.LoadMap(SimulatedMap.TwoRooms);
    simulator.RestoreMap(upgraded);
    Require(simulator.MapPoints.Any(point => Math.Abs(point.X) < 0.001 && Math.Abs(point.Y) < 0.001),
        "Restored legacy walls must remain in their original positions.");
    storage.Save(upgraded);
    var reloaded = storage.Load(SimulatedMap.TwoRooms);
    Require(reloaded is not null && reloaded.WallCells.SequenceEqual(upgraded.WallCells) &&
        reloaded.TemporaryCells.Length == 0 &&
        reloaded.LaserCells.SequenceEqual(upgraded.LaserCells), "Upgraded maps must survive saving and reloading.");
    var version2Map = legacyMap with
    {
        Version = 2,
        WallCells = expectedWalls,
        TemporaryCells = [],
        LaserCells = upgraded.LaserCells
    };
    var version2Json = JsonSerializer.Serialize(version2Map).Replace("\"TemporaryCells\":[],", "");
    File.WriteAllText(path, version2Json);
    var loadedVersion2 = storage.Load(SimulatedMap.TwoRooms)
        ?? throw new Exception("The version 2 map was not loaded.");
    Require(loadedVersion2.Version == MapStorage.CurrentVersion &&
        loadedVersion2.WallCells.SequenceEqual(expectedWalls) && loadedVersion2.TemporaryCells.Length == 0,
        "Version 2 maps without temporary cells must be upgraded.");
    var wallCells = new[] { 100 * SlamSimulator.GridWidth + 100, 100 * SlamSimulator.GridWidth + 104 };
    var temporaryCells = new[] { 120 * SlamSimulator.GridWidth + 200, 121 * SlamSimulator.GridWidth + 201 };
    var mixedMap = legacyMap with
    {
        Version = MapStorage.CurrentVersion,
        WallCells = wallCells,
        TemporaryCells = temporaryCells,
        LaserCells = [],
        ScanCount = 2
    };
    storage.Save(mixedMap);
    var loadedMixed = storage.Load(SimulatedMap.TwoRooms)
        ?? throw new Exception("The mixed map was not loaded.");
    Require(loadedMixed.WallCells.SequenceEqual(wallCells) && loadedMixed.TemporaryCells.SequenceEqual(temporaryCells),
        "Wall and temporary cells must survive saving and reloading.");
    simulator.LoadMap(SimulatedMap.TwoRooms);
    simulator.RestoreMap(loadedMixed);
    Require(simulator.WallPoints.Count == wallCells.Length && simulator.TemporaryPoints.Count == temporaryCells.Length &&
        simulator.MapPoints.Count == wallCells.Length + temporaryCells.Length,
        "Restored maps must keep walls and temporary obstacles in separate layers.");
    var resavedMixed = simulator.CreateSavedMap();
    Require(resavedMixed.Version == MapStorage.CurrentVersion &&
        resavedMixed.WallCells.SequenceEqual(wallCells) && resavedMixed.TemporaryCells.SequenceEqual(temporaryCells),
        "Saving a completed map must keep walls and temporary obstacles in separate layers.");
    try
    {
        storage.Save(mixedMap with { TemporaryCells = [wallCells[0], temporaryCells[1]] });
        throw new Exception("Overlapping wall and temporary cells must be rejected.");
    }
    catch (InvalidDataException)
    {
    }

    File.WriteAllText(path, JsonSerializer.Serialize(legacyMap with { WallCells = [oldWidth * 241] }));
    try
    {
        storage.Load(SimulatedMap.TwoRooms);
        throw new Exception("Out-of-range legacy cells must be rejected.");
    }
    catch (InvalidDataException)
    {
    }
}
finally
{
    Directory.Delete(testDirectory, recursive: true);
}

// Autonomous navigation: wire protocol and closed-loop driving of a virtual robot.
foreach (var (command, wire) in new[]
{
    (RobotCommand.Forward, "FRENTE"),
    (RobotCommand.TurnLeft, "ESQUERDA"),
    (RobotCommand.TurnRight, "DIREITA"),
    (RobotCommand.Back, "VOLTAR")
})
{
    Require(RobotCommandProtocol.ToWire(command) == wire, $"Command {command} must be sent as {wire}.");
}

static PointF[] AutonomousRoomScan(double x, double y, double heading)
{
    (double X1, double Y1, double X2, double Y2)[] walls =
    [
        (-2.6, -2.1, 2.6, -2.1),
        (2.6, -2.1, 2.6, 2.1),
        (2.6, 2.1, -2.6, 2.1),
        (-2.6, 2.1, -2.6, -2.1),
        (-0.45, -0.7, 0.45, -0.7),
        (0.45, -0.7, 0.45, 0.7),
        (0.45, 0.7, -0.45, 0.7),
        (-0.45, 0.7, -0.45, -0.7)
    ];
    var points = new List<PointF>(360);
    for (var degrees = 0; degrees < 360; degrees++)
    {
        var local = degrees * Math.PI / 180;
        var dx = Math.Cos(local + heading);
        var dy = Math.Sin(local + heading);
        var nearest = 6.5;
        foreach (var wall in walls)
        {
            var segmentX = wall.X2 - wall.X1;
            var segmentY = wall.Y2 - wall.Y1;
            var offsetX = wall.X1 - x;
            var offsetY = wall.Y1 - y;
            var denominator = dx * segmentY - dy * segmentX;
            if (Math.Abs(denominator) < 1e-9)
            {
                continue;
            }

            var rayDistance = (offsetX * segmentY - offsetY * segmentX) / denominator;
            var segmentPosition = (offsetX * dy - offsetY * dx) / denominator;
            if (rayDistance >= 0.08 && segmentPosition >= 0 && segmentPosition <= 1 && rayDistance < nearest)
            {
                nearest = rayDistance;
            }
        }

        if (nearest < 6.5)
        {
            points.Add(new PointF((float)(nearest * Math.Cos(local)), (float)(nearest * Math.Sin(local))));
        }
    }

    return points.ToArray();
}

const double robotStep = 0.12;
const double robotTurn = 15 * Math.PI / 180;
const double robotStartX = 1.1;
const double robotStartY = -0.9;
var robotX = robotStartX;
var robotY = robotStartY;
var robotHeading = 0d;
var navigationSimulator = new SlamSimulator();
navigationSimulator.BeginExternalMapping();
var navigator = new AutonomousNavigator();
navigator.Start();
var issuedCommands = new List<RobotCommand>();
var decisions = 0;
while (navigator.IsActive && decisions < 2500)
{
    var scan = AutonomousRoomScan(robotX, robotY, robotHeading);
    navigationSimulator.AddExternalScan(scan);
    var command = navigator.Update(new NavigationInput(
        navigationSimulator.EstimatedPose,
        navigationSimulator.CurrentScan,
        navigationSimulator.MapPoints,
        navigationSimulator.LaserCells,
        navigationSimulator.IsAwaitingInitialAlignment,
        navigationSimulator.IsLocalizationLost));
    if (command is RobotCommand robotCommand)
    {
        issuedCommands.Add(robotCommand);
        switch (robotCommand)
        {
            case RobotCommand.Forward:
                robotX += Math.Cos(robotHeading) * robotStep;
                robotY += Math.Sin(robotHeading) * robotStep;
                break;
            case RobotCommand.Back:
                robotX -= Math.Cos(robotHeading) * robotStep;
                robotY -= Math.Sin(robotHeading) * robotStep;
                break;
            case RobotCommand.TurnLeft:
                robotHeading += robotTurn;
                break;
            case RobotCommand.TurnRight:
                robotHeading -= robotTurn;
                break;
        }

        Require(Math.Sqrt(Math.Pow(robotX - robotStartX, 2) + Math.Pow(robotY - robotStartY, 2)) < 5,
            "The virtual robot must stay inside the room.");
        Require(robotX > -2.5 && robotX < 2.5 && robotY > -2.0 && robotY < 2.0,
            $"The robot must keep clear of the outer walls, got ({robotX:F2}, {robotY:F2}) after {issuedCommands.Count} commands.");
        Require(robotX < -0.55 || robotX > 0.55 || robotY < -0.8 || robotY > 0.8,
            $"The robot must keep clear of the central obstacle, got ({robotX:F2}, {robotY:F2}) after {issuedCommands.Count} commands.");
    }

    decisions++;
}

Require(navigator.Phase == NavigationPhase.Completed,
    $"Autonomous navigation must map the room and return to the origin, ended as {navigator.Phase} " +
    $"('{navigator.Status}') after {issuedCommands.Count} commands.");
var returnedDistance = Math.Sqrt(Math.Pow(robotX - robotStartX, 2) + Math.Pow(robotY - robotStartY, 2));
Require(returnedDistance <= 0.35,
    $"The robot must return to the point of origin, distance was {returnedDistance:F2} m.");
Require(issuedCommands.Count(command => command == RobotCommand.Forward) > 20,
    "Autonomous navigation must drive the robot around the room.");
Require(issuedCommands.Contains(RobotCommand.TurnLeft) && issuedCommands.Contains(RobotCommand.TurnRight),
    "Autonomous navigation must turn to both sides while exploring.");
Require(navigationSimulator.LaserCells.Count > 10000,
    $"Autonomous navigation must map the room, only {navigationSimulator.LaserCells.Count} free cells were seen.");

// A robot that never moves must fall back to VOLTAR and then be aborted instead of looping forever.
var stalledSimulator = new SlamSimulator();
stalledSimulator.BeginExternalMapping();
stalledSimulator.AddExternalScan(AutonomousRoomScan(robotStartX, robotStartY, 0));
var stalledNavigator = new AutonomousNavigator();
stalledNavigator.Start();
var stalledCommands = new List<RobotCommand>();
for (var i = 0; i < 60 && stalledNavigator.IsActive; i++)
{
    var command = stalledNavigator.Update(new NavigationInput(
        stalledSimulator.EstimatedPose,
        stalledSimulator.CurrentScan,
        stalledSimulator.MapPoints,
        stalledSimulator.LaserCells,
        stalledSimulator.IsAwaitingInitialAlignment,
        stalledSimulator.IsLocalizationLost));
    if (command is RobotCommand stalledCommand)
    {
        stalledCommands.Add(stalledCommand);
    }
}

Require(stalledCommands.Contains(RobotCommand.Back) && stalledNavigator.Phase == NavigationPhase.Aborted,
    $"A robot that does not answer must trigger VOLTAR and abort, phase {stalledNavigator.Phase}.");

static double PointToSegmentDistanceSquared(float x, float y, PointF start, PointF end)
{
    var dx = end.X - start.X;
    var dy = end.Y - start.Y;
    var lengthSquared = dx * dx + dy * dy;
    if (lengthSquared <= 1e-9)
    {
        var offsetX = x - start.X;
        var offsetY = y - start.Y;
        return offsetX * offsetX + offsetY * offsetY;
    }

    var progress = Math.Clamp(((x - start.X) * dx + (y - start.Y) * dy) / lengthSquared, 0, 1);
    var closestX = start.X + progress * dx;
    var closestY = start.Y + progress * dy;
    var distanceX = x - closestX;
    var distanceY = y - closestY;
    return distanceX * distanceX + distanceY * distanceY;
}

// Saved-map navigation: the simulation drives the robot along the environment route over the
// restored map, keeps the map untouched and returns to the point where the simulation started.
foreach (var map in Enum.GetValues<SimulatedMap>())
{
    var mappingSimulator = new SlamSimulator();
    mappingSimulator.LoadMap(map);
    var mappingSteps = 0;
    while (!mappingSimulator.IsComplete && mappingSteps < 4000)
    {
        mappingSimulator.Step();
        mappingSteps++;
        Require(!mappingSimulator.IsLocalizationLost,
            $"The robot must stay localized while mapping {map} at step {mappingSteps}.");
        var mappedPose = mappingSimulator.EstimatedPose;
        if (map == SimulatedMap.CorridorRooms)
        {
            Require(Math.Sqrt(Math.Pow(mappedPose.X - 1.0, 2) + Math.Pow(mappedPose.Y - 0.45, 2)) >= 0.5,
                $"The mapping route must steer around the corridor obstacle, got ({mappedPose.X:F2}, {mappedPose.Y:F2}).");
            Require(Math.Sqrt(Math.Pow(mappedPose.X + 2.0, 2) + Math.Pow(mappedPose.Y - 0.45, 2)) >= 0.48,
                $"The mapping route must steer around the second corridor obstacle, got ({mappedPose.X:F2}, {mappedPose.Y:F2}).");
            Require(Math.Sqrt(Math.Pow(mappedPose.X - 2.2, 2) + Math.Pow(mappedPose.Y + 0.45, 2)) >= 0.48,
                $"The mapping route must steer around the third corridor obstacle, got ({mappedPose.X:F2}, {mappedPose.Y:F2}).");
        }
        else if (map == SimulatedMap.Maze)
        {
            Require(Math.Sqrt(Math.Pow(mappedPose.X + 3.0, 2) + Math.Pow(mappedPose.Y + 2.7, 2)) >= 0.55,
                $"The mapping route must steer around the maze obstacle, got ({mappedPose.X:F2}, {mappedPose.Y:F2}).");
        }
    }

    Require(mappingSimulator.IsComplete &&
        (map is not (SimulatedMap.CorridorRooms or SimulatedMap.Maze) || mappingSimulator.ScanCount > 1000),
        $"The route for {map} must complete and cover the environment.");

    var saved = mappingSimulator.CreateSavedMap();
    var savedMapSimulator = new SlamSimulator();
    savedMapSimulator.LoadMap(map);
    savedMapSimulator.RestoreMap(saved);
    var mapPoints = savedMapSimulator.MapPoints.ToArray();
    var wallPoints = savedMapSimulator.WallPoints.ToArray();
    var temporaryPoints = savedMapSimulator.TemporaryPoints.ToArray();
    var laserCells = savedMapSimulator.LaserCells.ToArray();
    savedMapSimulator.StartNavigation();
    Require(savedMapSimulator.IsNavigating && !savedMapSimulator.IsNavigationComplete &&
        savedMapSimulator.IsComplete,
        $"Starting navigation on the saved {map} map must keep the map complete.");
    var navigationSteps = 0;
    while (savedMapSimulator.IsNavigating && navigationSteps < 4000)
    {
        savedMapSimulator.StepNavigation();
        navigationSteps++;
        Require(!savedMapSimulator.IsLocalizationLost,
            $"The robot must stay localized while navigating {map} at step {navigationSteps}.");
    }

    Require(savedMapSimulator.IsNavigationComplete && !savedMapSimulator.IsNavigating &&
        savedMapSimulator.IsComplete,
        $"The navigation of {map} must return to the origin.");
    var returnDistance = Math.Sqrt(
        Math.Pow(savedMapSimulator.EstimatedPose.X - saved.Pose.X, 2) +
        Math.Pow(savedMapSimulator.EstimatedPose.Y - saved.Pose.Y, 2));
    Require(returnDistance <= 0.35,
        $"The robot must return to the origin of the saved {map} map, distance was {returnDistance:F2} m.");
    Require(savedMapSimulator.MapPoints.SequenceEqual(mapPoints) &&
        savedMapSimulator.WallPoints.SequenceEqual(wallPoints) &&
        savedMapSimulator.TemporaryPoints.SequenceEqual(temporaryPoints) &&
        savedMapSimulator.LaserCells.SequenceEqual(laserCells),
        $"Navigating the saved {map} map must not change the map.");

    // One more run for the first environment checks that navigation can be repeated.
    if (map == SimulatedMap.TwoRooms)
    {
        savedMapSimulator.StartNavigation();
        var repeatSteps = 0;
        while (savedMapSimulator.IsNavigating && repeatSteps < 4000)
        {
            savedMapSimulator.StepNavigation();
            repeatSteps++;
        }

        Require(savedMapSimulator.IsNavigationComplete,
            "Navigation over the saved map must be repeatable.");
    }

    // Coverage planning and cleanup over the saved map.
    var cleanupSimulator = new SlamSimulator();
    cleanupSimulator.LoadMap(map);
    cleanupSimulator.RestoreMap(saved);
    var originPose = cleanupSimulator.EstimatedPose;
    var coveragePlan = CoveragePathPlanner.Plan(
        cleanupSimulator.WallPoints, cleanupSimulator.TemporaryPoints, cleanupSimulator.LaserCells, originPose);
    Require(coveragePlan.Path.Count >= 2,
        $"Coverage planning for {map} must produce a path, got {coveragePlan.Path.Count} points.");
    var planStart = coveragePlan.Path[0];
    var planEnd = coveragePlan.Path[^1];
    Require(Math.Sqrt(Math.Pow(planStart.X - originPose.X, 2) + Math.Pow(planStart.Y - originPose.Y, 2)) <= 0.05,
        $"The coverage path for {map} must start at the origin.");
    Require(Math.Sqrt(Math.Pow(planEnd.X - originPose.X, 2) + Math.Pow(planEnd.Y - originPose.Y, 2)) <= 0.05,
        $"The coverage path for {map} must end at the origin.");
    var planBoundsMinX = SlamSimulator.GridOriginX;
    var planBoundsMinY = SlamSimulator.GridOriginY;
    var planBoundsMaxX = SlamSimulator.GridOriginX + (SlamSimulator.GridWidth - 1) * SlamSimulator.GridResolution;
    var planBoundsMaxY = SlamSimulator.GridOriginY + (SlamSimulator.GridHeight - 1) * SlamSimulator.GridResolution;
    var minimumClearanceSquared = double.MaxValue;
    foreach (var point in coveragePlan.Path)
    {
        Require(float.IsFinite(point.X) && float.IsFinite(point.Y) &&
            point.X >= planBoundsMinX && point.X <= planBoundsMaxX &&
            point.Y >= planBoundsMinY && point.Y <= planBoundsMaxY,
            $"The coverage path for {map} must stay inside the map bounds, got ({point.X:F2}, {point.Y:F2}).");
        foreach (var wallPoint in cleanupSimulator.WallPoints)
        {
            var dx = point.X - wallPoint.X;
            var dy = point.Y - wallPoint.Y;
            var distanceSquared = dx * dx + dy * dy;
            if (distanceSquared < minimumClearanceSquared)
            {
                minimumClearanceSquared = distanceSquared;
            }
        }
    }

    Require(minimumClearanceSquared >= 0.15 * 0.15,
        $"The coverage path for {map} must keep clear of fixed walls, minimum distance {Math.Sqrt(minimumClearanceSquared):F3} m.");

    const double testResolution = 0.1;
    const double coverageTolerance = CoveragePathPlanner.SweepSpacing / 2 + 0.2;
    var testWidth = (int)Math.Ceiling(SlamSimulator.GridWidth * SlamSimulator.GridResolution / testResolution);
    var testHeight = (int)Math.Ceiling(SlamSimulator.GridHeight * SlamSimulator.GridResolution / testResolution);
    var testPassable = new bool[testWidth * testHeight];
    foreach (var index in saved.LaserCells)
    {
        var x = index % SlamSimulator.GridWidth / 4;
        var y = index / SlamSimulator.GridWidth / 4;
        testPassable[y * testWidth + x] = true;
    }

    foreach (var temporaryPoint in cleanupSimulator.TemporaryPoints)
    {
        var fineX = (int)Math.Round((temporaryPoint.X - SlamSimulator.GridOriginX) / SlamSimulator.GridResolution);
        var fineY = (int)Math.Round((temporaryPoint.Y - SlamSimulator.GridOriginY) / SlamSimulator.GridResolution);
        if (fineX < 0 || fineX >= SlamSimulator.GridWidth ||
            fineY < 0 || fineY >= SlamSimulator.GridHeight)
        {
            continue;
        }

        var x = fineX / 4;
        var y = fineY / 4;
        testPassable[y * testWidth + x] = true;
    }

    var clearanceSquared = CoveragePathPlanner.ObstacleClearance * CoveragePathPlanner.ObstacleClearance;
    var blockRadius = (int)Math.Ceiling(CoveragePathPlanner.ObstacleClearance / testResolution);
    foreach (var wallPoint in cleanupSimulator.WallPoints)
    {
        var centerX = (wallPoint.X - SlamSimulator.GridOriginX) / testResolution;
        var centerY = (wallPoint.Y - SlamSimulator.GridOriginY) / testResolution;
        var baseX = (int)Math.Floor(centerX);
        var baseY = (int)Math.Floor(centerY);
        for (var cy = Math.Max(0, baseY - blockRadius); cy <= Math.Min(testHeight - 1, baseY + blockRadius); cy++)
        {
            for (var cx = Math.Max(0, baseX - blockRadius); cx <= Math.Min(testWidth - 1, baseX + blockRadius); cx++)
            {
                var dx = (cx + 0.5 - centerX) * testResolution;
                var dy = (cy + 0.5 - centerY) * testResolution;
                if (dx * dx + dy * dy <= clearanceSquared)
                {
                    testPassable[cy * testWidth + cx] = false;
                }
            }
        }
    }

    var testOriginX = (int)Math.Floor((originPose.X - SlamSimulator.GridOriginX) / testResolution);
    var testOriginY = (int)Math.Floor((originPose.Y - SlamSimulator.GridOriginY) / testResolution);
    var testOriginCell = testOriginY * testWidth + testOriginX;
    Require(testOriginX >= 0 && testOriginX < testWidth && testOriginY >= 0 && testOriginY < testHeight &&
        testPassable[testOriginCell], $"The saved origin for {map} must be in free space.");
    var testReachable = new bool[testWidth * testHeight];
    var testQueue = new Queue<int>();
    testReachable[testOriginCell] = true;
    testQueue.Enqueue(testOriginCell);
    while (testQueue.Count > 0)
    {
        var cell = testQueue.Dequeue();
        var x = cell % testWidth;
        var y = cell / testWidth;
        foreach (var (nx, ny) in new[] { (x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1) })
        {
            if (nx < 0 || nx >= testWidth || ny < 0 || ny >= testHeight)
            {
                continue;
            }

            var next = ny * testWidth + nx;
            if (testReachable[next] || !testPassable[next])
            {
                continue;
            }

            testReachable[next] = true;
            testQueue.Enqueue(next);
        }
    }

    var coverageSquared = coverageTolerance * coverageTolerance;
    var testCovered = new bool[testWidth * testHeight];
    for (var index = 0; index + 1 < coveragePlan.Path.Count; index++)
    {
        var start = coveragePlan.Path[index];
        var end = coveragePlan.Path[index + 1];
        var minX = Math.Max(0, (int)Math.Floor(
            (Math.Min(start.X, end.X) - coverageTolerance - SlamSimulator.GridOriginX) / testResolution));
        var maxX = Math.Min(testWidth - 1, (int)Math.Floor(
            (Math.Max(start.X, end.X) + coverageTolerance - SlamSimulator.GridOriginX) / testResolution));
        var minY = Math.Max(0, (int)Math.Floor(
            (Math.Min(start.Y, end.Y) - coverageTolerance - SlamSimulator.GridOriginY) / testResolution));
        var maxY = Math.Min(testHeight - 1, (int)Math.Floor(
            (Math.Max(start.Y, end.Y) + coverageTolerance - SlamSimulator.GridOriginY) / testResolution));
        for (var cy = minY; cy <= maxY; cy++)
        {
            for (var cx = minX; cx <= maxX; cx++)
            {
                var cell = cy * testWidth + cx;
                if (testCovered[cell] || !testReachable[cell])
                {
                    continue;
                }

                var worldX = (float)(SlamSimulator.GridOriginX + (cx + 0.5) * testResolution);
                var worldY = (float)(SlamSimulator.GridOriginY + (cy + 0.5) * testResolution);
                if (PointToSegmentDistanceSquared(worldX, worldY, start, end) <= coverageSquared)
                {
                    testCovered[cell] = true;
                }
            }
        }
    }

    var uncoveredCells = 0;
    var firstUncovered = string.Empty;
    for (var cell = 0; cell < testReachable.Length; cell++)
    {
        if (testReachable[cell] && !testCovered[cell])
        {
            uncoveredCells++;
            if (firstUncovered.Length == 0)
            {
                firstUncovered = $"first at ({SlamSimulator.GridOriginX + (cell % testWidth + 0.5) * testResolution:F2}, " +
                    $"{SlamSimulator.GridOriginY + (cell / testWidth + 0.5) * testResolution:F2})";
            }
        }
    }

    Require(uncoveredCells == 0,
        $"The coverage path for {map} must cover all reachable free space, {uncoveredCells} cells uncovered {firstUncovered}.");

    if (map == SimulatedMap.TwoRooms)
    {
        var sideRuns = RoomRuns(coveragePlan.Path, point => point.X > 0.01f ? "R" : point.X < -0.01f ? "L" : null);
        Require(sideRuns.Count == 3 && sideRuns[0] == sideRuns[2],
            $"The coverage path for {map} must finish one room before cleaning the other, got sides {string.Join(" ", sideRuns)}.");
    }

    if (map == SimulatedMap.CorridorRooms)
    {
        var roomRuns = RoomRuns(coveragePlan.Path, CorridorRoom);
        foreach (var room in new[] { "TL", "TM", "BL", "BM", "BR" })
        {
            Require(roomRuns.Count(name => name == room) == 1,
                $"The coverage path for {map} must clean room {room} in a single visit, got {string.Join(" ", roomRuns)}.");
        }

        Require(roomRuns.Count(name => name == "TR") == 2 && roomRuns[0] == "TR" && roomRuns[^1] == "TR",
            $"The coverage path for {map} must start and finish in the origin room, got {string.Join(" ", roomRuns)}.");
    }

    var cleanupMapPoints = cleanupSimulator.MapPoints.ToArray();
    var cleanupWallPoints = cleanupSimulator.WallPoints.ToArray();
    var cleanupTemporaryPoints = cleanupSimulator.TemporaryPoints.ToArray();
    var cleanupLaserCells = cleanupSimulator.LaserCells.ToArray();
    cleanupSimulator.StartCleanup(coveragePlan.Path);
    Require(cleanupSimulator.IsCleaning && !cleanupSimulator.IsCleaningComplete && cleanupSimulator.IsComplete,
        $"Starting cleanup on the saved {map} map must keep the map complete.");
    Require(cleanupSimulator.CleanupTraversedPoints == 1,
        $"Starting cleanup on the saved {map} map must report only the start point as traversed, got {cleanupSimulator.CleanupTraversedPoints}.");
    var cleanupSteps = 0;
    var cleanupLostSteps = 0;
    var cleanupTraversedPoints = cleanupSimulator.CleanupTraversedPoints;
    while (cleanupSimulator.IsCleaning && cleanupSteps < 20000)
    {
        cleanupSimulator.StepCleanup();
        cleanupSteps++;
        Require(cleanupSimulator.CleanupTraversedPoints >= cleanupTraversedPoints,
            $"Cleanup of {map} must not reduce the traversed points, went from {cleanupTraversedPoints} to {cleanupSimulator.CleanupTraversedPoints}.");
        cleanupTraversedPoints = cleanupSimulator.CleanupTraversedPoints;
        if (cleanupSimulator.IsLocalizationLost)
        {
            cleanupLostSteps++;
        }
    }

    Require(cleanupSteps > 0 && cleanupLostSteps * 10 <= cleanupSteps,
        $"Cleanup of {map} must keep localization, lost at {cleanupLostSteps} of {cleanupSteps} steps.");

    Require(cleanupSimulator.IsCleaningComplete && !cleanupSimulator.IsCleaning && cleanupSimulator.IsComplete,
        $"Cleanup of {map} must complete along the planned path, ended after {cleanupSteps} steps.");
    Require(cleanupSimulator.CleanupTraversedPoints == coveragePlan.Path.Count,
        $"Completed cleanup of {map} must report the whole path as traversed, got {cleanupSimulator.CleanupTraversedPoints} of {coveragePlan.Path.Count}.");
    var cleanupReturnDistance = Math.Sqrt(
        Math.Pow(cleanupSimulator.EstimatedPose.X - originPose.X, 2) +
        Math.Pow(cleanupSimulator.EstimatedPose.Y - originPose.Y, 2));
    Require(cleanupReturnDistance <= 0.35,
        $"The clean-up robot must return to the origin of the saved {map} map, distance was {cleanupReturnDistance:F2} m.");
    Require(cleanupSimulator.MapPoints.SequenceEqual(cleanupMapPoints) &&
        cleanupSimulator.WallPoints.SequenceEqual(cleanupWallPoints) &&
        cleanupSimulator.TemporaryPoints.SequenceEqual(cleanupTemporaryPoints) &&
        cleanupSimulator.LaserCells.SequenceEqual(cleanupLaserCells),
        $"Cleaning the saved {map} map must not change the map.");

    if (map == SimulatedMap.TwoRooms)
    {
        try
        {
            cleanupSimulator.StartCleanup([new PointF(0, 0)]);
            throw new Exception("Cleanup must require a path with at least two points.");
        }
        catch (ArgumentException)
        {
        }

        cleanupSimulator.StartCleanup(coveragePlan.Path);
        for (var step = 0; step < 20 && cleanupSimulator.IsCleaning; step++)
        {
            cleanupSimulator.StepCleanup();
        }

        var partialTraversedPoints = cleanupSimulator.CleanupTraversedPoints;
        Require(partialTraversedPoints >= 1 && partialTraversedPoints < coveragePlan.Path.Count,
            $"Pausing cleanup must keep the partial progress, got {partialTraversedPoints} of {coveragePlan.Path.Count} points.");
        cleanupSimulator.StopCleanup();
        Require(cleanupSimulator.CleanupTraversedPoints == partialTraversedPoints,
            "Stopping cleanup must preserve the traversed points.");
    }
}

var incompleteSimulator = new SlamSimulator();
try
{
    incompleteSimulator.StartNavigation();
    throw new Exception("Navigation must require a completed map.");
}
catch (InvalidOperationException)
{
}

try
{
    incompleteSimulator.StepNavigation();
    throw new Exception("Stepping the navigation must require a started navigation.");
}
catch (InvalidOperationException)
{
}

try
{
    incompleteSimulator.StartCleanup([new PointF(0, 0), new PointF(1, 0)]);
    throw new Exception("Cleanup must require a completed map.");
}
catch (InvalidOperationException)
{
}

try
{
    incompleteSimulator.StepCleanup();
    throw new Exception("Stepping the cleanup must require a started cleanup.");
}
catch (InvalidOperationException)
{
}

var emptyCoveragePlan = CoveragePathPlanner.Plan(
    Array.Empty<PointF>(), Array.Empty<PointF>(), Array.Empty<int>(), new Pose2D(0, 0, 0));
Require(emptyCoveragePlan.Path.Count == 0,
    "Coverage planning without mapped free space must return an empty path.");

// Temporary obstacles must be ignored by the coverage plan, even when they cut the mapped area.
{
    const int minX = 220;
    const int maxX = 340;
    const int minY = 180;
    const int maxY = 300;
    const int temporaryMinX = 276;
    const int temporaryMaxX = 283;
    var temporaryPoints = new List<PointF>();
    for (var x = temporaryMinX; x <= temporaryMaxX; x++)
    {
        for (var y = minY; y <= maxY; y++)
        {
            temporaryPoints.Add(WallCell(x, y));
        }
    }

    var wallPoints = new List<PointF>();
    var laserCells = new List<int>();
    for (var x = minX; x <= maxX; x++)
    {
        if (x >= temporaryMinX && x <= temporaryMaxX)
        {
            continue;
        }

        for (var y = minY; y <= maxY; y++)
        {
            laserCells.Add(y * SlamSimulator.GridWidth + x);
        }
    }

    for (var x = minX; x <= maxX; x++)
    {
        wallPoints.Add(WallCell(x, minY));
        wallPoints.Add(WallCell(x, maxY));
    }

    for (var y = minY; y <= maxY; y++)
    {
        wallPoints.Add(WallCell(minX, y));
        wallPoints.Add(WallCell(maxX, y));
    }

    var temporaryCoveragePlan = CoveragePathPlanner.Plan(
        wallPoints, temporaryPoints, laserCells, new Pose2D(0, 0, 0));
    Require(temporaryCoveragePlan.Path.Count >= 2 &&
        temporaryCoveragePlan.Path.Min(point => point.X) < -0.9f &&
        temporaryCoveragePlan.Path.Max(point => point.X) > 0.9f,
        "The coverage plan must cross temporary obstacles and cover both sides.");
}

// Configurable beam counts in the simulator, parser and saved maps.
static PointF[] ParseBeamScan(LidarScanParser parser)
{
    var errors = new List<string>();
    IReadOnlyList<PointF>? completed = null;
    parser.ProtocolError += error => errors.Add(error);
    parser.ScanCompleted += scan => completed = scan;
    var payload = string.Join('\n', Enumerable.Range(0, 360).Select(degrees => $"{degrees},1000").Append("0,1000")) + "\n";
    parser.Process(payload.AsSpan());
    Require(errors.Count == 0, $"The parser must accept the beam scan, got '{string.Join("; ", errors)}'.");
    return completed?.ToArray() ?? throw new Exception("The parser did not complete a scan.");
}

foreach (var beamCount in new[] { 180, 360 })
{
    Require(LidarBeamSettings.IsSupported(beamCount), $"{beamCount} beams must be supported.");
    var beamSimulator = new SlamSimulator();
    beamSimulator.SetBeamCount(beamCount);
    beamSimulator.LoadMap(SimulatedMap.OpenRoom);
    var centeredScan = beamSimulator.GenerateScan(new Pose2D(0, 0, 0));
    Require(centeredScan.Length == beamCount,
        $"The simulator must generate {beamCount} beams per scan, got {centeredScan.Length}.");
    var secondAngle = Math.Atan2(centeredScan[1].Y, centeredScan[1].X) * 180 / Math.PI;
    Require(Math.Abs(secondAngle - 360.0 / beamCount) < 0.05,
        $"The simulator beam spacing for {beamCount} beams must be {360.0 / beamCount}°, got {secondAngle:F2}°.");

    var mappingSimulator = new SlamSimulator();
    mappingSimulator.LoadMap(SimulatedMap.TwoRooms);
    mappingSimulator.SetBeamCount(beamCount);
    mappingSimulator.Reset();
    for (var step = 0; step < 60; step++)
    {
        mappingSimulator.Step();
        Require(!mappingSimulator.IsLocalizationLost,
            $"The simulator with {beamCount} beams must stay localized at step {step}.");
    }

    var parser = new LidarScanParser(beamCount);
    var parsedScan = ParseBeamScan(parser);
    Require(parsedScan.Length == beamCount,
        $"The parser must reduce 360 readings to {beamCount} beams, got {parsedScan.Length}.");
    var beamStep = 360.0 / beamCount;
    for (var i = 0; i < parsedScan.Length; i++)
    {
        var angle = Math.Atan2(parsedScan[i].Y, parsedScan[i].X) * 180 / Math.PI;
        if (angle < 0)
        {
            angle += 360;
        }

        Require(Math.Abs(angle - i * beamStep) < 0.05,
            $"Parsed beam {i} for {beamCount} beams must be at {i * beamStep:F1}°, got {angle:F2}°.");
    }

    var reducedRoomScan = RoomScan(27 * Math.PI / 180)
        .Where((_, index) => index % (360 / beamCount) == 0)
        .ToArray();
    var reducedSimulator = new SlamSimulator();
    reducedSimulator.BeginExternalMapping();
    reducedSimulator.AddExternalScan(reducedRoomScan);
    Require(!reducedSimulator.IsAwaitingInitialAlignment &&
        AngleError(reducedSimulator.EstimatedPose.Theta, 63 * Math.PI / 180) < 2 * Math.PI / 180,
        $"USB mapping with {beamCount} beams must determine the initial orientation.");
}

Require(!LidarBeamSettings.IsSupported(45), "45 beams must not be supported.");
try
{
    new SlamSimulator().SetBeamCount(45);
    throw new Exception("Unsupported beam counts must be rejected by the simulator.");
}
catch (ArgumentOutOfRangeException)
{
}

try
{
    _ = new LidarScanParser(45);
    throw new Exception("Unsupported beam counts must be rejected by the parser.");
}
catch (ArgumentOutOfRangeException)
{
}

var changingParser = new LidarScanParser(360);
var changingScanCounts = new List<int>();
changingParser.ScanCompleted += scan => changingScanCounts.Add(scan.Count);
var firstHalf = string.Join('\n', Enumerable.Range(0, 182).Select(degrees => $"{degrees},1000")) + "\n";
changingParser.Process(firstHalf.AsSpan());
changingParser.BeamCount = 180;
var secondHalf = string.Join('\n',
    Enumerable.Range(182, 178).Select(degrees => $"{degrees},1000")
        .Concat(Enumerable.Range(0, 360).Select(degrees => $"{degrees},1000"))
        .Append("0,1000")) + "\n";
changingParser.Process(secondHalf.AsSpan());
Require(changingScanCounts.Count == 1 && changingScanCounts[0] == 180,
    $"Changing beams mid-scan must discard the partial scan and emit only 180-beam scans, got {string.Join(", ", changingScanCounts)}.");

// Lost samples can skip the 0°/360° region; each revolution must still close its own scan.
static void CheckRevolutionBoundary(bool descending)
{
    var scans = new List<PointF[]>();
    var parser = new LidarScanParser(360);
    parser.ScanCompleted += scan => scans.Add(scan.ToArray());
    var lines = new List<string>();
    if (descending)
    {
        lines.AddRange(Enumerable.Range(0, 251).Select(i => $"{359 - i},1000"));
        lines.AddRange(Enumerable.Range(0, 260).Select(i => $"{259 - i},2000"));
        lines.Add("359,2000");
    }
    else
    {
        lines.AddRange(Enumerable.Range(0, 251).Select(degrees => $"{degrees},1000"));
        lines.AddRange(Enumerable.Range(100, 260).Select(degrees => $"{degrees},2000"));
        lines.Add("0,2000");
    }

    parser.Process((string.Join('\n', lines) + "\n").AsSpan());
    Require(scans.Count == 2 && scans[0].Length == 251 && scans[1].Length == 260,
        $"A {(descending ? "descending" : "ascending")} scan with samples lost around 0°/360° must close one scan per revolution, got [{string.Join(", ", scans.Select(scan => scan.Length))}].");
    Require(scans[0].All(point => Math.Abs(Math.Sqrt(point.X * point.X + point.Y * point.Y) - 1) < 0.001f) &&
        scans[1].All(point => Math.Abs(Math.Sqrt(point.X * point.X + point.Y * point.Y) - 2) < 0.001f),
        $"A {(descending ? "descending" : "ascending")} scan must not merge readings from the next revolution.");
}

CheckRevolutionBoundary(descending: false);
CheckRevolutionBoundary(descending: true);

var beamDirectory = Path.Combine(Path.GetTempPath(), $"lidar-beam-check-{Guid.NewGuid():N}");
Directory.CreateDirectory(beamDirectory);
try
{
    var beamStorage = new MapStorage(beamDirectory);
    var scan360 = Enumerable.Range(0, 360)
        .Select(degrees =>
        {
            var angle = degrees * Math.PI / 180;
            return new SavedPoint((float)Math.Cos(angle), (float)Math.Sin(angle));
        })
        .ToArray();
    var map360 = new SavedMap
    {
        Version = MapStorage.CurrentVersion,
        Environment = SimulatedMap.TwoRooms,
        Pose = new Pose2D(0, 0, 0),
        WallCells = [],
        TemporaryCells = [],
        LaserCells = [],
        Scan = scan360,
        ScanCount = 1,
        MatchError = 0
    };
    beamStorage.Save(map360);
    var loaded360 = beamStorage.Load(SimulatedMap.TwoRooms)
        ?? throw new Exception("The 360-beam map was not loaded.");
    Require(loaded360.Scan.Length == 360, "Saved maps must accept 360 scan points.");
    try
    {
        beamStorage.Save(map360 with { Scan = scan360.Append(new SavedPoint(0, 0)).ToArray() });
        throw new Exception("Saved maps must reject more than 360 scan points.");
    }
    catch (InvalidDataException)
    {
    }

    var beamSettings = new BeamSettingsStorage(beamDirectory);
    Require(beamSettings.Load() is null, "Missing beam settings must fall back to the default.");
    foreach (var beamCount in new[] { 180, 360 })
    {
        var settings = new BeamSettings(beamCount);
        beamSettings.Save(settings);
        Require(beamSettings.Load() == settings, $"Beam setting {beamCount} must survive saving and loading.");
    }

    File.WriteAllText(Path.Combine(beamDirectory, "beam-settings.json"), "{\"BeamCount\":45}");
    Require(beamSettings.Load() is null, "Invalid persisted beam counts must be ignored.");
    try
    {
        beamSettings.Save(new BeamSettings(45));
        throw new Exception("Unsupported beam counts must be rejected by settings storage.");
    }
    catch (InvalidDataException)
    {
    }
}
finally
{
    Directory.Delete(beamDirectory, recursive: true);
}

static PointF WallCell(int x, int y) =>
    new(
        (float)(SlamSimulator.GridOriginX + x * SlamSimulator.GridResolution),
        (float)(SlamSimulator.GridOriginY + y * SlamSimulator.GridResolution));

static List<string> RoomRuns(IReadOnlyList<PointF> path, Func<PointF, string?> roomLabel)
{
    var runs = new List<string>();
    foreach (var point in path)
    {
        var room = roomLabel(point);
        if (room is not null && (runs.Count == 0 || runs[^1] != room))
        {
            runs.Add(room);
        }
    }

    return runs;
}

static string? CorridorRoom(PointF point)
{
    if (point.Y > 1.02f)
    {
        if (point.X < -1.8f)
        {
            return "TL";
        }

        return point.X > 1.8f ? "TR" : "TM";
    }

    if (point.Y < -1.02f)
    {
        if (point.X < -1.4f)
        {
            return "BL";
        }

        return point.X > 2.0f ? "BR" : "BM";
    }

    return "corridor";
}

static PointF[] Cells(params (int X, int Y)[] cells) =>
    cells.Select(cell => WallCell(cell.X, cell.Y)).ToArray();

var straightWall = Cells((0, 10), (2, 10), (4, 10), (7, 10), (10, 10), (13, 10));
var straightLines = WallLineBuilder.Build(straightWall);
Require(straightLines.Count == 1 && straightLines[0].Length == 2,
    $"A straight wall must become one simplified line, got {straightLines.Count} line(s).");
var straightLine = straightLines[0];
Require(Math.Abs(Math.Min(straightLine[0].X, straightLine[1].X) - WallCell(0, 10).X) < 1e-4 &&
    Math.Abs(Math.Max(straightLine[0].X, straightLine[1].X) - WallCell(13, 10).X) < 1e-4 &&
    Math.Abs(straightLine[0].Y - WallCell(0, 10).Y) < 1e-4 &&
    Math.Abs(straightLine[1].Y - WallCell(0, 10).Y) < 1e-4,
    "A straight wall must keep its endpoints and stay collinear.");

var cornerWall = Cells(
    (0, 10), (2, 10), (4, 10), (6, 10), (8, 10), (10, 10),
    (10, 12), (10, 14), (10, 16), (10, 18), (10, 20));
var cornerLines = WallLineBuilder.Build(cornerWall);
Require(cornerLines.Count == 1 && cornerLines[0].Length == 3,
    $"An L-shaped wall must become one simplified polyline, got {cornerLines.Count} line(s).");
var cornerLine = cornerLines[0];
var wallCorner = WallCell(10, 10);
Require(cornerLine.Any(point => Math.Abs(point.X - wallCorner.X) < 1e-4 && Math.Abs(point.Y - wallCorner.Y) < 1e-4),
    "An L-shaped wall must keep its corner.");

var parallelWalls = Cells(
    (0, 10), (3, 10), (6, 10), (9, 10),
    (0, 18), (3, 18), (6, 18), (9, 18));
var parallelLines = WallLineBuilder.Build(parallelWalls);
Require(parallelLines.Count == 2 && parallelLines.All(line => line.Length == 2),
    "Separated parallel walls must stay separate lines.");
Require(parallelLines.Count(line => line.All(point => Math.Abs(point.Y - WallCell(0, 10).Y) < 1e-4)) == 1 &&
    parallelLines.Count(line => line.All(point => Math.Abs(point.Y - WallCell(0, 18).Y) < 1e-4)) == 1,
    "Each parallel wall must stay on its own side.");

var noisyWall = Enumerable.Range(0, 60)
    .Select(i => WallCell(10 + i, 20 + i % 3 - 1))
    .ToArray();
var noisyLines = WallLineBuilder.Build(noisyWall);
Require(noisyLines.Count == 1 && noisyLines[0].Length == 2 &&
    Math.Abs(noisyLines[0][0].X - noisyLines[0][1].X) > 1.4f &&
    Math.Abs(noisyLines[0][0].Y - WallCell(0, 20).Y) < 0.03f &&
    Math.Abs(noisyLines[0][1].Y - WallCell(0, 20).Y) < 0.03f,
    $"A noisy straight wall must become one regular line, got {noisyLines.Count} line(s).");

var isolatedWall = WallLineBuilder.Build(Cells((5, 5)));
Require(isolatedWall.Count == 1 && isolatedWall[0].Length == 1,
    "An isolated wall point must be preserved.");
var splitWall = WallLineBuilder.Build(Cells((0, 5), (20, 5)));
Require(splitWall.Count == 2 && splitWall.All(line => line.Length == 1),
    "A gap wider than the maximum must split the wall into separate points.");
Require(WallLineBuilder.Build(Array.Empty<PointF>()).Count == 0,
    "An empty wall must produce no lines.");

Console.WriteLine("Initial alignment checks passed.");


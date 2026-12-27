using System.Diagnostics;
using System.Drawing;
using System.Reflection;
using LidarSlamDemo;

static void Measure(string name, int iterations, Action action)
{
    action();
    GC.Collect();
    GC.WaitForPendingFinalizers();
    GC.Collect();
    var allocatedBefore = GC.GetTotalAllocatedBytes(precise: true);
    var stopwatch = Stopwatch.StartNew();
    for (var i = 0; i < iterations; i++)
    {
        action();
    }

    stopwatch.Stop();
    var allocated = GC.GetTotalAllocatedBytes(precise: true) - allocatedBefore;
    Console.WriteLine(
        $"{name,-42} {stopwatch.Elapsed.TotalMilliseconds / iterations,8:F2} ms/op " +
        $"{allocated / Math.Max(1, iterations) / 1024.0,9:F1} KB/op");
}

Console.WriteLine($"{"Cenário",-42} {"Tempo",14} {"Alocação",15}");

var warmup = new SlamSimulator();
for (var i = 0; i < 20; i++)
{
    warmup.Step();
}

var simulator = new SlamSimulator();
for (var i = 0; i < 60; i++)
{
    simulator.Step();
}

Measure("SlamSimulator.Step", 60, () =>
{
    if (simulator.IsComplete)
    {
        simulator.Reset();
    }

    simulator.Step();
});

var distancesField = typeof(SlamSimulator).GetField("_mapDistances", BindingFlags.Instance | BindingFlags.NonPublic)!;
var distances = (double[])distancesField.GetValue(simulator)!;
var rebuildDistanceField = typeof(SlamSimulator).GetMethod("RebuildDistanceField", BindingFlags.Instance | BindingFlags.NonPublic)!;
var generateScan = typeof(SlamSimulator).GetMethod("GenerateScan", BindingFlags.Instance | BindingFlags.NonPublic)!;
var currentScan = simulator.CurrentScan;
var estimatedPose = simulator.EstimatedPose;

Measure("GenerateScan (180 raios)", 100, () => generateScan.Invoke(simulator, [estimatedPose]));
Measure("RebuildDistanceField", 20, () => rebuildDistanceField.Invoke(simulator, null));

var externalScan = new PointF[currentScan.Count];
for (var i = 0; i < externalScan.Length; i++)
{
    externalScan[i] = new PointF(currentScan[i].X, -currentScan[i].Y);
}

Measure("SlamSimulator.LocateScan (rastreamento)", 30, () => simulator.LocateScan(externalScan));
Measure("ScanLocalizer.TryLocate (rastreamento)", 30, () =>
    ScanLocalizer.TryLocate(currentScan, estimatedPose, distances, out _, out _));

var flatWall = Enumerable.Range(0, 60)
    .Select(i => new PointF((float)(0.5 + i * 0.05), 1.2f))
    .ToArray();
Measure("ScanLocalizer.TryLocate (fallback 180°)", 5, () =>
    ScanLocalizer.TryLocate(flatWall, estimatedPose, distances, out _, out _));

Measure("InitialWallAlignment.TryFindRotation", 20, () =>
    InitialWallAlignment.TryFindRotation(currentScan, out _));

var appliedScans = Enumerable.Range(0, 24)
    .Select(i => new ScanFix(currentScan.ToArray(), true,
        new Pose2D(estimatedPose.X + i * 0.05, estimatedPose.Y, estimatedPose.Theta), 0.01))
    .ToArray();
var applyIndex = 0;
Measure("SlamSimulator.ApplyScan (mapa muda)", 24, () =>
{
    simulator.ApplyScan(appliedScans[applyIndex++ % appliedScans.Length]);
});

var navSimulator = new SlamSimulator();
navSimulator.BeginExternalMapping();
var navigator = new AutonomousNavigator();
navigator.Start();
navSimulator.AddExternalScan(MakeRoom(0));
foreach (var headingDegrees in new[] { 0d, 15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165 })
{
    navSimulator.AddExternalScan(MakeRoom(headingDegrees * Math.PI / 180));
}

var navPose = new Pose2D(1.1, -0.9, 0);
var navMap = navSimulator.MapPoints.ToArray();
var navLaser = navSimulator.LaserCells.ToArray();
var navScan = navSimulator.CurrentScan;
const double robotStep = 0.12;
const double robotTurn = 15 * Math.PI / 180;
var navStopwatch = Stopwatch.StartNew();
var navCalls = 0;
var navAllocatedBefore = GC.GetTotalAllocatedBytes(precise: true);
for (var i = 0; i < 400 && navigator.IsActive; i++)
{
    var command = navigator.Update(new NavigationInput(navPose, navScan, navMap, navLaser, false, false));
    navCalls++;
    if (command is not RobotCommand robotCommand)
    {
        continue;
    }

    navPose = robotCommand switch
    {
        RobotCommand.Forward => navPose with
        {
            X = navPose.X + Math.Cos(navPose.Theta) * robotStep,
            Y = navPose.Y + Math.Sin(navPose.Theta) * robotStep
        },
        RobotCommand.Back => navPose with
        {
            X = navPose.X - Math.Cos(navPose.Theta) * robotStep,
            Y = navPose.Y - Math.Sin(navPose.Theta) * robotStep
        },
        RobotCommand.TurnLeft => navPose with { Theta = navPose.Theta + robotTurn },
        RobotCommand.TurnRight => navPose with { Theta = navPose.Theta - robotTurn },
        _ => navPose
    };
}

navStopwatch.Stop();
var navAllocated = GC.GetTotalAllocatedBytes(precise: true) - navAllocatedBefore;
Console.WriteLine(
    $"{"AutonomousNavigator.Update (ativo)",-42} {navStopwatch.Elapsed.TotalMilliseconds / Math.Max(1, navCalls),8:F2} ms/op " +
    $"{navAllocated / Math.Max(1, navCalls) / 1024.0,9:F1} KB/op");

var parser = new LidarScanParser();
parser.ScanCompleted += _ => { };
var payload = BuildPayload();
Measure("LidarScanParser.Process (180 linhas)", 1000, () => parser.Process(payload.AsSpan()));

var mapDirectory = Path.Combine(Path.GetTempPath(), $"lidar-perf-probe-{Guid.NewGuid():N}");
var storage = new MapStorage(mapDirectory);
var map = new SavedMap
{
    Version = MapStorage.CurrentVersion,
    Environment = SimulatedMap.TwoRooms,
    Pose = new Pose2D(0, 0, 0),
    WallCells = Enumerable.Range(0, 6000).Select(i => 100 * SlamSimulator.GridWidth + i).ToArray(),
    TemporaryCells = [],
    LaserCells = Enumerable.Range(0, 60000).Select(i => i * 4).ToArray(),
    Scan = [],
    ScanCount = 1,
    MatchError = 0.1
};
Measure("MapStorage.Save (60k células laser)", 5, () => storage.Save(map));
Measure("MapStorage.Load (60k células laser)", 5, () => storage.Load(SimulatedMap.TwoRooms));
Directory.Delete(mapDirectory, recursive: true);

var renderSimulator = new SlamSimulator();
for (var i = 0; i < 40; i++)
{
    renderSimulator.Step();
}

using var canvas = new MapCanvas
{
    WallPoints = renderSimulator.WallPoints,
    TemporaryPoints = renderSimulator.TemporaryPoints,
    LaserCells = renderSimulator.LaserCells,
    CurrentScan = renderSimulator.CurrentScan,
    RobotPose = renderSimulator.EstimatedPose,
    ScanPose = renderSimulator.EstimatedPose
};
using var renderBitmap = new Bitmap(1200, 800);
using var renderGraphics = Graphics.FromImage(renderBitmap);
var renderSize = new Size(1200, 800);
Measure("MapCanvas.Render (pintura completa)", 60, () => canvas.Render(renderGraphics, renderSize));
Measure("MapCanvas.Render (camada base recriada)", 30, () =>
{
    canvas.InvalidateBaseLayer();
    canvas.Render(renderGraphics, renderSize);
});
Measure("MapCanvas.Render (histórico de laser recriado)", 5, () =>
{
    canvas.ResetLaserHistory();
    canvas.Render(renderGraphics, renderSize);
});

static string BuildPayload()
{
    var builder = new System.Text.StringBuilder();
    for (var i = 0; i < 180; i++)
    {
        builder.Append(i * 2).Append(',').Append(500 + i).Append('\n');
    }

    return builder.ToString();
}

static PointF[] MakeRoom(double heading)
{
    var points = new List<PointF>(360);
    for (var degrees = 0; degrees < 360; degrees++)
    {
        var local = degrees * Math.PI / 180;
        var x = Math.Cos(local + heading);
        var y = Math.Sin(local + heading);
        var distanceX = Math.Abs(x) > 1e-9 ? (x > 0 ? 2 : -4) / x : double.PositiveInfinity;
        var distanceY = Math.Abs(y) > 1e-9 ? (y > 0 ? 1.5 : -2.5) / y : double.PositiveInfinity;
        var distance = Math.Min(distanceX, distanceY);
        if (distance <= 0 || distance > 6.5)
        {
            continue;
        }

        points.Add(new PointF((float)(distance * Math.Cos(local)), (float)(distance * Math.Sin(local))));
    }

    return points.ToArray();
}

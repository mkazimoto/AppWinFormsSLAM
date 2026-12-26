using System.Drawing;

namespace LidarSlamDemo;

internal sealed class SlamSimulator
{
    private const int RayCount = 180;
    private const double MaxRange = 6.5;
    private const double MatchDistance = 0.55;
    private const int ClearPassesToRemove = 3;
    private const double WallMergeDistance = 0.05;
    internal const double GridResolution = 0.025;
    internal const double GridOriginX = -7;
    internal const double GridOriginY = -6;
    internal const int GridWidth = 561;
    internal const int GridHeight = 481;
    private const double StepDistance = 0.045;
    private const double TurnAngle = 0.09;

    private static readonly PointF[] TwoRoomRoute =
    [
        new(4.3f, 3.35f),
        new(4.3f, -3.35f),
        new(1.3f, -3.35f),
        new(1.3f, 0),
        new(-1.3f, 0),
        new(-1.3f, 3.35f),
        new(-4.3f, 3.35f),
        new(-4.3f, -3.35f),
        new(-1.3f, -3.35f),
        new(-1.3f, 0),
        new(1.3f, 0),
        new(1.3f, 3.35f)
    ];

    private static readonly PointF[] OpenRoomRoute =
    [
        new(4.3f, 3.35f),
        new(-4.3f, 3.35f),
        new(-4.3f, -3.35f),
        new(4.3f, -3.35f),
        new(4.3f, 1.3f),
        new(0, 1.3f),
        new(4.3f, 1.3f)
    ];

    private static readonly PointF[] IslandRoomRoute =
    [
        new(4.3f, 3.35f),
        new(-4.3f, 3.35f),
        new(-4.3f, -3.35f),
        new(4.3f, -3.35f),
        new(4.3f, -1.2f),
        new(0, -1.2f),
        new(4.3f, -1.2f)
    ];

    private readonly List<Segment> _segments = [];
    private readonly List<CircleObstacle> _circles = [];
    private readonly List<PointF> _mapPoints = [];
    private readonly HashSet<int> _mappedCells = [];
    private readonly int[] _clearPassCounts = new int[GridWidth * GridHeight];
    private readonly List<int> _laserCells = [];
    private readonly bool[] _seenLaserCells = new bool[GridWidth * GridHeight];
    private readonly Random _random = new(41);
    private readonly double[] _mapDistances = new double[GridWidth * GridHeight];

    private Pose2D _truePose;
    private Pose2D _odometryPose;
    private Pose2D _previousOdometryPose;
    private PointF[] _route = [];
    private int _nextWaypoint;

    public SlamSimulator()
    {
        LoadMap(SimulatedMap.TwoRooms);
    }

    public Pose2D EstimatedPose { get; private set; }
    public IReadOnlyList<PointF> MapPoints => _mapPoints;
    public IReadOnlyList<int> LaserCells => _laserCells;
    public IReadOnlyList<PointF> CurrentScan { get; private set; } = Array.Empty<PointF>();
    public int ScanCount { get; private set; }
    public double LastMatchError { get; private set; }
    public bool IsComplete { get; private set; }
    public SimulatedMap CurrentMap { get; private set; }
    public bool IsAwaitingInitialAlignment { get; private set; }
    public bool IsLocalizationLost { get; private set; }

    public void LoadMap(SimulatedMap map)
    {
        var route = map switch
        {
            SimulatedMap.TwoRooms => TwoRoomRoute,
            SimulatedMap.OpenRoom => OpenRoomRoute,
            SimulatedMap.IslandRoom => IslandRoomRoute,
            _ => throw new ArgumentOutOfRangeException(nameof(map))
        };

        _segments.Clear();
        _circles.Clear();
        _route = route;
        CurrentMap = map;
        CreateScene(map);
        Reset();
    }

    public SavedMap CreateSavedMap()
    {
        if (!IsComplete)
        {
            throw new InvalidOperationException("Somente mapas concluídos podem ser salvos.");
        }

        return new SavedMap
        {
            Version = MapStorage.CurrentVersion,
            Environment = CurrentMap,
            Pose = EstimatedPose,
            WallCells = _mappedCells.ToArray(),
            LaserCells = _laserCells.ToArray(),
            Scan = CurrentScan.Select(point => new SavedPoint(point.X, point.Y)).ToArray(),
            ScanCount = ScanCount,
            MatchError = double.IsNaN(LastMatchError) ? null : LastMatchError
        };
    }

    public void RestoreMap(SavedMap saved)
    {
        if (saved.Environment != CurrentMap)
        {
            throw new InvalidOperationException("O mapa salvo não corresponde ao ambiente selecionado.");
        }

        _mappedCells.Clear();
        _mapPoints.Clear();
        Array.Clear(_clearPassCounts);
        Array.Fill(_mapDistances, MatchDistance * MatchDistance);
        foreach (var index in saved.WallCells)
        {
            var x = index % GridWidth;
            var y = index / GridWidth;
            var point = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mappedCells.Add(index);
            _mapPoints.Add(point);
            AddPointToDistanceField(point, x, y);
        }

        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        foreach (var index in saved.LaserCells)
        {
            _seenLaserCells[index] = true;
            _laserCells.Add(index);
        }

        EstimatedPose = saved.Pose;
        CurrentScan = saved.Scan.Select(point => new PointF(point.X, point.Y)).ToArray();
        ScanCount = saved.ScanCount;
        LastMatchError = saved.MatchError ?? double.NaN;
        IsComplete = true;
    }

    public void Reset()
    {
        var start = _route[0];
        var next = _route[1];
        _truePose = new Pose2D(start.X, start.Y, Math.Atan2(next.Y - start.Y, next.X - start.X));
        _odometryPose = _truePose;
        _previousOdometryPose = _odometryPose;
        _nextWaypoint = 1;
        EstimatedPose = _truePose;
        _mapPoints.Clear();
        _mappedCells.Clear();
        Array.Clear(_clearPassCounts);
        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        Array.Fill(_mapDistances, MatchDistance * MatchDistance);
        ScanCount = 0;
        LastMatchError = 0;
        IsComplete = false;
        IsAwaitingInitialAlignment = false;
        IsLocalizationLost = false;
        CurrentScan = GenerateScan(_truePose);
        AddScanToMap(CurrentScan, EstimatedPose);
        ScanCount++;
    }

    public void BeginExternalMapping()
    {
        _mapPoints.Clear();
        _mappedCells.Clear();
        Array.Clear(_clearPassCounts);
        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        Array.Fill(_mapDistances, MatchDistance * MatchDistance);
        EstimatedPose = new Pose2D(0, 0, 0);
        CurrentScan = Array.Empty<PointF>();
        ScanCount = 0;
        LastMatchError = double.NaN;
        IsComplete = false;
        IsAwaitingInitialAlignment = true;
        IsLocalizationLost = false;
    }

    public void AddExternalScan(IReadOnlyList<PointF> scan)
    {
        if (scan.Count > 0)
        {
            ApplyScan(LocateScan(scan));
        }
    }

    // Only reads the map, so the expensive search can run off the UI thread.
    public ScanFix LocateScan(IReadOnlyList<PointF> scan)
    {
        var points = scan.Select(point => new PointF(point.X, -point.Y)).ToArray();
        if (IsAwaitingInitialAlignment)
        {
            var aligned = InitialWallAlignment.TryFindRotation(scan, out var rotation);
            return new ScanFix(points, aligned, new Pose2D(0, 0, WrapAngle(Math.PI / 2 - rotation)), double.NaN);
        }

        var located = ScanLocalizer.TryLocate(points, EstimatedPose, _mapDistances, out var pose, out var error);
        return new ScanFix(points, located, pose, error);
    }

    public void ApplyScan(ScanFix fix)
    {
        CurrentScan = fix.Scan;
        if (IsAwaitingInitialAlignment)
        {
            if (!fix.Found)
            {
                return;
            }

            IsAwaitingInitialAlignment = false;
        }
        else
        {
            IsLocalizationLost = !fix.Found;
            LastMatchError = fix.Error;
            if (!fix.Found)
            {
                return;
            }
        }

        EstimatedPose = fix.Pose;
        AddScanToMap(CurrentScan, EstimatedPose, preserveWalls: true);
        ScanCount++;
    }

    public void Step()
    {
        if (IsComplete)
        {
            throw new InvalidOperationException("Reinicie a simulação antes de iniciar outro mapeamento.");
        }

        var oldTruePose = _truePose;
        MoveAlongRoute();

        var trueDeltaX = _truePose.X - oldTruePose.X;
        var trueDeltaY = _truePose.Y - oldTruePose.Y;
        _previousOdometryPose = _odometryPose;
        _odometryPose = new Pose2D(
            _odometryPose.X + trueDeltaX + NextNoise(0.006),
            _odometryPose.Y + trueDeltaY + NextNoise(0.006),
            WrapAngle(_odometryPose.Theta + WrapAngle(_truePose.Theta - oldTruePose.Theta) + NextNoise(0.003)));

        var scan = GenerateScan(_truePose);
        var prediction = Compose(EstimatedPose, GetOdometryDelta());
        var (estimatedPose, error) = MatchScan(scan, prediction);
        EstimatedPose = estimatedPose;
        LastMatchError = error;
        CurrentScan = scan;
        AddScanToMap(scan, EstimatedPose);
        ScanCount++;
    }

    private void MoveAlongRoute()
    {
        var target = _route[_nextWaypoint];
        var dx = target.X - _truePose.X;
        var dy = target.Y - _truePose.Y;
        var distance = Math.Sqrt(dx * dx + dy * dy);
        var heading = Math.Atan2(dy, dx);
        var headingError = WrapAngle(heading - _truePose.Theta);

        if (Math.Abs(headingError) > TurnAngle)
        {
            _truePose = _truePose with { Theta = WrapAngle(_truePose.Theta + Math.Sign(headingError) * TurnAngle) };
            return;
        }

        if (distance <= StepDistance)
        {
            _truePose = new Pose2D(target.X, target.Y, heading);
            if (_nextWaypoint == 0)
            {
                IsComplete = true;
                return;
            }

            _nextWaypoint++;
            if (_nextWaypoint == _route.Length)
            {
                _nextWaypoint = 0;
            }

            return;
        }

        _truePose = new Pose2D(
            _truePose.X + StepDistance * dx / distance,
            _truePose.Y + StepDistance * dy / distance,
            heading);
    }

    private Pose2D GetOdometryDelta()
    {
        var worldDeltaX = _odometryPose.X - _previousOdometryPose.X;
        var worldDeltaY = _odometryPose.Y - _previousOdometryPose.Y;
        var c = Math.Cos(_previousOdometryPose.Theta);
        var s = Math.Sin(_previousOdometryPose.Theta);

        return new Pose2D(
            c * worldDeltaX + s * worldDeltaY,
            -s * worldDeltaX + c * worldDeltaY,
            WrapAngle(_odometryPose.Theta - _previousOdometryPose.Theta));
    }

    private static Pose2D Compose(Pose2D pose, Pose2D relative)
    {
        var c = Math.Cos(pose.Theta);
        var s = Math.Sin(pose.Theta);
        return new Pose2D(
            pose.X + c * relative.X - s * relative.Y,
            pose.Y + s * relative.X + c * relative.Y,
            WrapAngle(pose.Theta + relative.Theta));
    }

    private (Pose2D Pose, double Error) MatchScan(IReadOnlyList<PointF> current, Pose2D prediction)
    {
        if (current.Count == 0)
        {
            return (prediction, double.NaN);
        }

        var bestPose = prediction;
        var bestError = double.MaxValue;
        const double translationWindow = 0.12;
        const double translationStep = 0.04;
        const double angleWindow = 0.05;
        const double angleStep = 0.025;
        const int sampleStride = 3;

        for (var dxOffset = -translationWindow; dxOffset <= translationWindow + 1e-6; dxOffset += translationStep)
        {
            for (var dyOffset = -translationWindow; dyOffset <= translationWindow + 1e-6; dyOffset += translationStep)
            {
                for (var angleOffset = -angleWindow; angleOffset <= angleWindow + 1e-6; angleOffset += angleStep)
                {
                    var candidate = new Pose2D(
                        prediction.X + dxOffset,
                        prediction.Y + dyOffset,
                        WrapAngle(prediction.Theta + angleOffset));
                    var error = ScanError(current, candidate, sampleStride);
                    if (error < bestError)
                    {
                        bestError = error;
                        bestPose = candidate;
                    }
                }
            }
        }

        return (bestPose, bestError);
    }

    private double ScanError(
        IReadOnlyList<PointF> current,
        Pose2D candidate,
        int sampleStride)
    {
        var c = Math.Cos(candidate.Theta);
        var s = Math.Sin(candidate.Theta);
        var totalError = 0d;
        var samples = 0;

        for (var i = 0; i < current.Count; i += sampleStride)
        {
            var transformedX = candidate.X + c * current[i].X - s * current[i].Y;
            var transformedY = candidate.Y + s * current[i].X + c * current[i].Y;
            var x = (int)Math.Round((transformedX - GridOriginX) / GridResolution);
            var y = (int)Math.Round((transformedY - GridOriginY) / GridResolution);
            totalError += x >= 0 && x < GridWidth && y >= 0 && y < GridHeight
                ? _mapDistances[y * GridWidth + x]
                : MatchDistance * MatchDistance;
            samples++;
        }

        return totalError / samples;
    }

    private PointF[] GenerateScan(Pose2D pose)
    {
        var returns = new List<PointF>(RayCount);
        for (var ray = 0; ray < RayCount; ray++)
        {
            var localAngle = ray * (Math.PI * 2 / RayCount);
            var worldAngle = pose.Theta + localAngle;
            var distance = CastRay(pose.X, pose.Y, Math.Cos(worldAngle), Math.Sin(worldAngle));
            if (distance < MaxRange)
            {
                distance = Math.Max(0.08, distance + NextNoise(0.008));
                returns.Add(new PointF(
                    (float)(distance * Math.Cos(localAngle)),
                    (float)(distance * Math.Sin(localAngle))));
            }
        }

        return returns.ToArray();
    }

    private double CastRay(double originX, double originY, double directionX, double directionY)
    {
        var nearest = MaxRange;
        foreach (var segment in _segments)
        {
            var segmentX = segment.X2 - segment.X1;
            var segmentY = segment.Y2 - segment.Y1;
            var offsetX = segment.X1 - originX;
            var offsetY = segment.Y1 - originY;
            var denominator = directionX * segmentY - directionY * segmentX;
            if (Math.Abs(denominator) < 1e-9)
            {
                continue;
            }

            var rayDistance = (offsetX * segmentY - offsetY * segmentX) / denominator;
            var segmentPosition = (offsetX * directionY - offsetY * directionX) / denominator;
            if (rayDistance >= 0.08 && segmentPosition >= 0 && segmentPosition <= 1 && rayDistance < nearest)
            {
                nearest = rayDistance;
            }
        }

        foreach (var circle in _circles)
        {
            var offsetX = originX - circle.X;
            var offsetY = originY - circle.Y;
            var b = 2 * (offsetX * directionX + offsetY * directionY);
            var c = offsetX * offsetX + offsetY * offsetY - circle.Radius * circle.Radius;
            var discriminant = b * b - 4 * c;
            if (discriminant < 0)
            {
                continue;
            }

            var root = Math.Sqrt(discriminant);
            var near = (-b - root) / 2;
            var far = (-b + root) / 2;
            var hit = near >= 0.08 ? near : far;
            if (hit >= 0.08 && hit < nearest)
            {
                nearest = hit;
            }
        }

        return nearest;
    }

    private void AddScanToMap(IEnumerable<PointF> scan, Pose2D pose, bool preserveWalls = false)
    {
        var c = Math.Cos(pose.Theta);
        var s = Math.Sin(pose.Theta);
        var originX = (int)Math.Round((pose.X - GridOriginX) / GridResolution);
        var originY = (int)Math.Round((pose.Y - GridOriginY) / GridResolution);
        var observedFreeCells = new HashSet<int>();
        var observedHitCells = new HashSet<int>();
        var newWalls = new List<(PointF Point, int X, int Y)>();
        foreach (var point in scan)
        {
            var worldX = pose.X + c * point.X - s * point.Y;
            var worldY = pose.Y + s * point.X + c * point.Y;
            var x = (int)Math.Round((worldX - GridOriginX) / GridResolution);
            var y = (int)Math.Round((worldY - GridOriginY) / GridResolution);
            AddLaserCells(originX, originY, x, y, observedFreeCells);
            if (x < 0 || x >= GridWidth || y < 0 || y >= GridHeight)
            {
                continue;
            }

            var index = y * GridWidth + x;
            observedHitCells.Add(index);
            // Sensor noise must not thicken walls that are already on a static map.
            if (preserveWalls && _mapDistances[index] <= WallMergeDistance * WallMergeDistance + 1e-6 ||
                !_mappedCells.Add(index))
            {
                continue;
            }

            var mapPoint = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mapPoints.Add(mapPoint);
            newWalls.Add((mapPoint, x, y));
        }

        foreach (var wall in newWalls)
        {
            AddPointToDistanceField(wall.Point, wall.X, wall.Y);
        }

        if (preserveWalls)
        {
            return;
        }

        foreach (var index in observedHitCells)
        {
            _clearPassCounts[index] = 0;
        }

        foreach (var index in observedFreeCells)
        {
            if (observedHitCells.Contains(index) || !_mappedCells.Contains(index))
            {
                continue;
            }

            if (++_clearPassCounts[index] >= ClearPassesToRemove)
            {
                RemoveMappedCell(index);
            }
        }
    }

    private void AddLaserCells(int x, int y, int endX, int endY, HashSet<int> observedFreeCells)
    {
        var dx = Math.Abs(endX - x);
        var dy = -Math.Abs(endY - y);
        var stepX = x < endX ? 1 : -1;
        var stepY = y < endY ? 1 : -1;
        var error = dx + dy;

        while (x != endX || y != endY)
        {
            if (x >= 0 && x < GridWidth && y >= 0 && y < GridHeight)
            {
                var index = y * GridWidth + x;
                if (_mappedCells.Contains(index))
                {
                    observedFreeCells.Add(index);
                }

                if (!_seenLaserCells[index])
                {
                    _seenLaserCells[index] = true;
                    _laserCells.Add(index);
                }
            }

            var doubledError = 2 * error;
            if (doubledError >= dy)
            {
                error += dy;
                x += stepX;
            }

            if (doubledError <= dx)
            {
                error += dx;
                y += stepY;
            }
        }
    }

    private void RemoveMappedCell(int index)
    {
        if (!_mappedCells.Remove(index))
        {
            return;
        }

        var centerX = index % GridWidth;
        var centerY = index / GridWidth;
        var point = new PointF(
            (float)(GridOriginX + centerX * GridResolution),
            (float)(GridOriginY + centerY * GridResolution));
        _mapPoints.Remove(point);

        var radius = (int)Math.Ceiling(MatchDistance / GridResolution);
        for (var y = Math.Max(0, centerY - radius); y <= Math.Min(GridHeight - 1, centerY + radius); y++)
        {
            for (var x = Math.Max(0, centerX - radius); x <= Math.Min(GridWidth - 1, centerX + radius); x++)
            {
                var removedDx = GridOriginX + x * GridResolution - point.X;
                var removedDy = GridOriginY + y * GridResolution - point.Y;
                var removedDistance = removedDx * removedDx + removedDy * removedDy;
                var indexToUpdate = y * GridWidth + x;
                if (_mapDistances[indexToUpdate] + 1e-6 < removedDistance)
                {
                    continue;
                }

                var nearestDistance = MatchDistance * MatchDistance;
                for (var nearbyY = Math.Max(0, y - radius); nearbyY <= Math.Min(GridHeight - 1, y + radius); nearbyY++)
                {
                    for (var nearbyX = Math.Max(0, x - radius); nearbyX <= Math.Min(GridWidth - 1, x + radius); nearbyX++)
                    {
                        if (!_mappedCells.Contains(nearbyY * GridWidth + nearbyX))
                        {
                            continue;
                        }

                        var dx = (nearbyX - x) * GridResolution;
                        var dy = (nearbyY - y) * GridResolution;
                        nearestDistance = Math.Min(nearestDistance, dx * dx + dy * dy);
                    }
                }

                _mapDistances[indexToUpdate] = nearestDistance;
            }
        }
    }

    private void AddPointToDistanceField(PointF point, int centerX, int centerY)
    {
        var radius = (int)Math.Ceiling(MatchDistance / GridResolution);

        for (var y = Math.Max(0, centerY - radius); y <= Math.Min(GridHeight - 1, centerY + radius); y++)
        {
            var dy = GridOriginY + y * GridResolution - point.Y;
            for (var x = Math.Max(0, centerX - radius); x <= Math.Min(GridWidth - 1, centerX + radius); x++)
            {
                var dx = GridOriginX + x * GridResolution - point.X;
                var distanceSquared = dx * dx + dy * dy;
                var index = y * GridWidth + x;
                if (distanceSquared < _mapDistances[index])
                {
                    _mapDistances[index] = distanceSquared;
                }
            }
        }
    }

    private void CreateScene(SimulatedMap map)
    {
        AddRectangle(-5, -4, 5, 4);
        switch (map)
        {
            case SimulatedMap.TwoRooms:
                AddSegment(0, -4, 0, -0.75);
                AddSegment(0, 0.75, 0, 4);
                AddRectangle(-3.4, 1.9, -2.4, 2.2);
                AddRectangle(2.6, -1.3, 2.95, 0.4);
                AddRectangle(-3.2, -1.4, -2.1, -0.5);
                _circles.Add(new CircleObstacle(2.3, -2.3, 0.48));
                break;
            case SimulatedMap.OpenRoom:
                AddRectangle(2.6, -1.3, 2.95, 0.4);
                AddRectangle(-3.2, -1.4, -2.1, -0.5);
                _circles.Add(new CircleObstacle(0.2, -2.3, 0.48));
                break;
            case SimulatedMap.IslandRoom:
                AddRectangle(-1.3, 1.0, 1.3, 2.4);
                _circles.Add(new CircleObstacle(-2.6, 0, 0.48));
                _circles.Add(new CircleObstacle(2.6, 0, 0.48));
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(map));
        }
    }

    private void AddRectangle(double left, double top, double right, double bottom)
    {
        AddSegment(left, top, right, top);
        AddSegment(right, top, right, bottom);
        AddSegment(right, bottom, left, bottom);
        AddSegment(left, bottom, left, top);
    }

    private void AddSegment(double x1, double y1, double x2, double y2) =>
        _segments.Add(new Segment(x1, y1, x2, y2));

    private double NextNoise(double standardDeviation)
    {
        var first = 1 - _random.NextDouble();
        var second = 1 - _random.NextDouble();
        return Math.Sqrt(-2 * Math.Log(first)) * Math.Cos(2 * Math.PI * second) * standardDeviation;
    }

    private static double WrapAngle(double angle)
    {
        while (angle > Math.PI)
        {
            angle -= 2 * Math.PI;
        }

        while (angle < -Math.PI)
        {
            angle += 2 * Math.PI;
        }

        return angle;
    }

    private readonly record struct Segment(double X1, double Y1, double X2, double Y2);
    private readonly record struct CircleObstacle(double X, double Y, double Radius);
}

internal readonly record struct Pose2D(double X, double Y, double Theta);

internal readonly record struct ScanFix(PointF[] Scan, bool Found, Pose2D Pose, double Error);

internal enum SimulatedMap
{
    TwoRooms,
    OpenRoom,
    IslandRoom
}
using System.Drawing;

namespace LidarSlamDemo;

internal sealed class SlamSimulator
{
    private const double MaxRange = 6.5;
    internal const double GridResolution = WallMap.GridResolution;
    internal const double GridOriginX = WallMap.GridOriginX;
    internal const double GridOriginY = WallMap.GridOriginY;
    internal const int GridWidth = WallMap.GridWidth;
    internal const int GridHeight = WallMap.GridHeight;
    private const double StepDistance = 0.045;
    private const double LidarRangeNoiseBase = 0.001;
    private const double LidarRangeNoiseScale = 0.002;
    private const double TurnAngle = 0.09;
    private const double CleanupStepDistance = 0.1;
    private const double CleanupTurnAngle = Math.PI / 12;
    private const double RoutePlanningResolution = 0.05;
    private const double RoutePlanningClearance = 0.34;
    private const double RouteClearance = 0.30;
    private const double RoutePlanningMargin = 0.15;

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

    private static readonly PointF[] CorridorRoomsRoute =
    [
        new(4.3f, 3.3f),
        new(3.4f, 2.4f),
        new(3.4f, 1.0f),
        new(3.4f, 0.1f),
        new(3.5f, -1.0f),
        new(3.5f, -2.8f),
        new(3.5f, -1.0f),
        new(3.5f, -0.1f),
        new(0.4f, 0.0f),
        new(0.4f, -1.0f),
        new(0.4f, -2.8f),
        new(0.4f, -1.0f),
        new(0.4f, 0.0f),
        new(-3.3f, 0.0f),
        new(-3.3f, -1.0f),
        new(-3.3f, -2.8f),
        new(-3.3f, -1.0f),
        new(-3.3f, 0.0f),
        new(-3.6f, 1.0f),
        new(-3.6f, 2.8f),
        new(-3.6f, 1.0f),
        new(-3.6f, 0.0f),
        new(0.0f, 0.0f),
        new(0.0f, 1.0f),
        new(0.0f, 2.4f),
        new(0.0f, 1.0f),
        new(0.0f, 0.0f),
        new(3.0f, 0.1f),
        new(3.4f, 1.0f),
        new(3.4f, 2.4f)
    ];

    private static readonly PointF[] MazeRoute =
    [
        new(4.3f, 3.4f),
        new(-4.0f, 3.4f),
        new(-4.0f, 1.8f),
        new(-4.0f, 3.4f),
        new(3.5f, 3.4f),
        new(3.5f, 0.4f),
        new(1.5f, -0.4f),
        new(-1.5f, 0.5f),
        new(-3.8f, 0.5f),
        new(-3.8f, -1.2f),
        new(-3.8f, -3.3f),
        new(-0.2f, -3.3f),
        new(-0.2f, -2.2f),
        new(3.8f, -2.2f),
        new(3.8f, -3.4f),
        new(3.8f, -2.2f),
        new(-3.8f, -2.2f),
        new(-3.8f, -1.2f),
        new(-3.8f, 0.5f),
        new(-1.5f, 0.5f),
        new(1.5f, -0.4f),
        new(3.5f, 0.4f),
        new(3.5f, 3.4f)
    ];

    private readonly List<Segment> _segments = [];
    private readonly List<CircleObstacle> _circles = [];
    private readonly WallMap _map = new();
    private readonly Random _random = new(41);

    private Pose2D _truePose;
    private Pose2D _odometryPose;
    private Pose2D _previousOdometryPose;
    private PointF[] _route = [];
    private int _nextWaypoint;
    private PointF[] _cleanupPath = [];
    private int _nextCleanupPoint;

    public SlamSimulator()
    {
        LoadMap(SimulatedMap.TwoRooms);
    }

    public Pose2D EstimatedPose { get; private set; }
    public IReadOnlyList<PointF> MapPoints => _map.MapPoints;
    public IReadOnlyList<PointF> WallPoints => _map.WallPoints;
    public int WallRevision => _map.WallRevision;
    public IReadOnlyList<PointF> TemporaryPoints => _map.TemporaryPoints;
    public int RemovedObstacleCells => _map.RemovedObstacleCells;
    public IReadOnlyList<int> LaserCells => _map.LaserCells;
    internal double[] MapDistances => _map.MapDistances;
    public IReadOnlyList<PointF> CurrentScan { get; private set; } = Array.Empty<PointF>();
    public int ScanCount { get; private set; }
    public double LastMatchError { get; private set; }
    public bool IsComplete { get; private set; }
    public SimulatedMap CurrentMap { get; private set; }
    public bool IsAwaitingInitialAlignment { get; private set; }
    public bool IsLocalizationLost { get; private set; }
    public bool IsNavigating { get; private set; }
    public bool IsNavigationComplete { get; private set; }
    public bool IsCleaning { get; private set; }
    public bool IsCleaningComplete { get; private set; }

    // Leading points of the cleanup path the robot has already reached.
    public int CleanupTraversedPoints => _cleanupPath.Length == 0
        ? 0
        : Math.Min(_nextCleanupPoint + (IsCleaningComplete ? 1 : 0), _cleanupPath.Length);

    public int BeamCount { get; private set; } = LidarBeamSettings.Default;

    public void SetBeamCount(int beamCount)
    {
        LidarBeamSettings.Validate(beamCount);
        BeamCount = beamCount;
    }

    public void LoadMap(SimulatedMap map)
    {
        var route = map switch
        {
            SimulatedMap.TwoRooms => TwoRoomRoute,
            SimulatedMap.OpenRoom => OpenRoomRoute,
            SimulatedMap.IslandRoom => IslandRoomRoute,
            SimulatedMap.CorridorRooms => CorridorRoomsRoute,
            SimulatedMap.Maze => MazeRoute,
            _ => throw new ArgumentOutOfRangeException(nameof(map))
        };

        _segments.Clear();
        _circles.Clear();
        CurrentMap = map;
        CreateScene(map);
        _route = BuildAvoidingRoute(route);
        Reset();
    }

    public SavedMap CreateSavedMap()
    {
        if (!IsComplete)
        {
            throw new InvalidOperationException("Somente mapas concluídos podem ser salvos.");
        }

        _map.CopyCellClassification(out var walls, out var temporary);
        var currentScan = CurrentScan;
        var savedScan = new SavedPoint[currentScan.Count];
        for (var i = 0; i < savedScan.Length; i++)
        {
            savedScan[i] = new SavedPoint(currentScan[i].X, currentScan[i].Y);
        }

        return new SavedMap
        {
            Version = MapStorage.CurrentVersion,
            Environment = CurrentMap,
            Pose = EstimatedPose,
            WallCells = walls,
            TemporaryCells = temporary,
            LaserCells = _map.LaserCells.ToArray(),
            Scan = savedScan,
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

        _map.Restore(saved.WallCells, saved.TemporaryCells ?? [], saved.LaserCells);
        EstimatedPose = saved.Pose;
        var restoredScan = new PointF[saved.Scan.Length];
        for (var i = 0; i < restoredScan.Length; i++)
        {
            restoredScan[i] = new PointF(saved.Scan[i].X, saved.Scan[i].Y);
        }

        CurrentScan = restoredScan;
        ScanCount = saved.ScanCount;
        LastMatchError = saved.MatchError ?? double.NaN;
        IsComplete = true;
        IsAwaitingInitialAlignment = false;
        IsLocalizationLost = false;
        IsNavigating = false;
        IsNavigationComplete = false;
        IsCleaning = false;
        IsCleaningComplete = false;
        _cleanupPath = [];
        _nextCleanupPoint = 0;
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
        _map.Reset();
        ScanCount = 0;
        LastMatchError = 0;
        IsComplete = false;
        IsAwaitingInitialAlignment = false;
        IsLocalizationLost = false;
        IsNavigating = false;
        IsNavigationComplete = false;
        IsCleaning = false;
        IsCleaningComplete = false;
        _cleanupPath = [];
        _nextCleanupPoint = 0;
        CurrentScan = GenerateScan(_truePose);
        AddScanToMap(CurrentScan, EstimatedPose);
        ScanCount++;
    }

    public void BeginExternalMapping()
    {
        _map.Reset();
        EstimatedPose = new Pose2D(0, 0, 0);
        CurrentScan = Array.Empty<PointF>();
        ScanCount = 0;
        LastMatchError = double.NaN;
        IsComplete = false;
        IsAwaitingInitialAlignment = true;
        IsLocalizationLost = false;
        IsNavigating = false;
        IsNavigationComplete = false;
        IsCleaning = false;
        IsCleaningComplete = false;
        _cleanupPath = [];
        _nextCleanupPoint = 0;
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
        var points = new PointF[scan.Count];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = new PointF(scan[i].X, -scan[i].Y);
        }

        if (IsAwaitingInitialAlignment)
        {
            var aligned = InitialWallAlignment.TryFindRotation(scan, out var rotation);
            return new ScanFix(points, aligned, new Pose2D(0, 0, WrapAngle(Math.PI / 2 - rotation)), double.NaN);
        }

        var located = ScanLocalizer.TryLocate(points, EstimatedPose, _map.MapDistances, out var pose, out var error);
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
        AddScanToMap(CurrentScan, EstimatedPose);
        ScanCount++;
    }

    public void Step()
    {
        if (IsComplete)
        {
            throw new InvalidOperationException("Reinicie a simulação antes de iniciar outro mapeamento.");
        }

        var oldTruePose = _truePose;
        if (MoveAlongRoute())
        {
            IsComplete = true;
        }

        var trueDeltaX = _truePose.X - oldTruePose.X;
        var trueDeltaY = _truePose.Y - oldTruePose.Y;
        _previousOdometryPose = _odometryPose;
        _odometryPose = new Pose2D(
            _odometryPose.X + trueDeltaX + NextNoise(0.006),
            _odometryPose.Y + trueDeltaY + NextNoise(0.006),
            WrapAngle(_odometryPose.Theta + WrapAngle(_truePose.Theta - oldTruePose.Theta) + NextNoise(0.003)));

        var scan = GenerateScan(_truePose);
        var prediction = Compose(EstimatedPose, GetOdometryDelta());
        var located = ScanLocalizer.TryLocate(scan, prediction, _map.MapDistances, out var estimatedPose, out var error);
        IsLocalizationLost = !located;
        LastMatchError = error;
        CurrentScan = scan;
        if (!located)
        {
            return;
        }

        EstimatedPose = estimatedPose;
        AddScanToMap(scan, EstimatedPose);
        ScanCount++;
    }

    // Drives the saved map along the environment route without adding scans to the map.
    public void StartNavigation()
    {
        if (!IsComplete)
        {
            throw new InvalidOperationException("Conclua o mapeamento antes de navegar pelo mapa.");
        }

        var start = _route[0];
        _truePose = new Pose2D(start.X, start.Y, EstimatedPose.Theta);
        _odometryPose = _truePose;
        _previousOdometryPose = _odometryPose;
        _nextWaypoint = 1;
        IsNavigating = true;
        IsNavigationComplete = false;
        IsCleaning = false;
        IsCleaningComplete = false;
    }

    public void StepNavigation()
    {
        if (!IsNavigating)
        {
            throw new InvalidOperationException("Inicie a navegação antes de continuar.");
        }

        var oldTruePose = _truePose;
        var reachedOrigin = MoveAlongRoute();

        var trueDeltaX = _truePose.X - oldTruePose.X;
        var trueDeltaY = _truePose.Y - oldTruePose.Y;
        _previousOdometryPose = _odometryPose;
        _odometryPose = new Pose2D(
            _odometryPose.X + trueDeltaX + NextNoise(0.006),
            _odometryPose.Y + trueDeltaY + NextNoise(0.006),
            WrapAngle(_odometryPose.Theta + WrapAngle(_truePose.Theta - oldTruePose.Theta) + NextNoise(0.003)));

        var scan = GenerateScan(_truePose);
        var prediction = Compose(EstimatedPose, GetOdometryDelta());
        var located = ScanLocalizer.TryLocate(scan, prediction, _map.MapDistances, out var estimatedPose, out var error);
        IsLocalizationLost = !located;
        LastMatchError = error;
        CurrentScan = scan;
        if (located)
        {
            EstimatedPose = estimatedPose;
            ScanCount++;
        }

        if (reachedOrigin)
        {
            IsNavigating = false;
            IsNavigationComplete = true;
        }
    }

    public void StartCleanup(IReadOnlyList<PointF> path)
    {
        if (!IsComplete)
        {
            throw new InvalidOperationException("Conclua ou carregue um mapa antes de iniciar a limpeza.");
        }

        if (path.Count < 2)
        {
            throw new ArgumentException("O percurso de limpeza precisa de pelo menos dois pontos.", nameof(path));
        }

        _cleanupPath = path.ToArray();
        _nextCleanupPoint = 1;
        var start = _cleanupPath[0];
        _truePose = new Pose2D(start.X, start.Y, EstimatedPose.Theta);
        _odometryPose = _truePose;
        _previousOdometryPose = _odometryPose;
        EstimatedPose = _truePose;
        IsNavigating = false;
        IsNavigationComplete = false;
        IsCleaning = true;
        IsCleaningComplete = false;
        IsLocalizationLost = false;
    }

    public void StepCleanup()
    {
        if (!IsCleaning)
        {
            throw new InvalidOperationException("Inicie a limpeza antes de continuar.");
        }

        var oldTruePose = _truePose;
        var reachedEnd = MoveAlongCleanupPath();

        var trueDeltaX = _truePose.X - oldTruePose.X;
        var trueDeltaY = _truePose.Y - oldTruePose.Y;
        _previousOdometryPose = _odometryPose;
        _odometryPose = new Pose2D(
            _odometryPose.X + trueDeltaX + NextNoise(0.006),
            _odometryPose.Y + trueDeltaY + NextNoise(0.006),
            WrapAngle(_odometryPose.Theta + WrapAngle(_truePose.Theta - oldTruePose.Theta) + NextNoise(0.003)));

        var scan = GenerateScan(_truePose);
        var prediction = Compose(EstimatedPose, GetOdometryDelta());
        var located = ScanLocalizer.TryLocate(scan, prediction, _map.MapDistances, out var estimatedPose, out var error);
        if (!located)
        {
            located = ScanLocalizer.TryLocate(
                scan, EstimatedPose, _map.MapDistances, out estimatedPose, out error);
        }

        IsLocalizationLost = !located;
        LastMatchError = error;
        CurrentScan = scan;
        if (located)
        {
            EstimatedPose = estimatedPose;
            ScanCount++;
        }

        if (reachedEnd)
        {
            IsCleaning = false;
            IsCleaningComplete = true;
        }
    }

    public void StopCleanup()
    {
        IsCleaning = false;
        IsCleaningComplete = false;
    }

    private bool MoveAlongCleanupPath()
    {
        var target = _cleanupPath[_nextCleanupPoint];
        var dx = target.X - _truePose.X;
        var dy = target.Y - _truePose.Y;
        var distance = Math.Sqrt(dx * dx + dy * dy);

        if (distance <= 1e-6)
        {
            if (_nextCleanupPoint >= _cleanupPath.Length - 1)
            {
                return true;
            }

            _nextCleanupPoint++;
            return false;
        }

        var heading = Math.Atan2(dy, dx);
        var headingError = WrapAngle(heading - _truePose.Theta);
        if (Math.Abs(headingError) > CleanupTurnAngle)
        {
            _truePose = _truePose with
            {
                Theta = WrapAngle(_truePose.Theta + Math.Sign(headingError) * CleanupTurnAngle)
            };
            return false;
        }

        if (distance <= CleanupStepDistance)
        {
            _truePose = new Pose2D(target.X, target.Y, heading);
            if (_nextCleanupPoint >= _cleanupPath.Length - 1)
            {
                return true;
            }

            _nextCleanupPoint++;
            return false;
        }

        _truePose = new Pose2D(
            _truePose.X + CleanupStepDistance * dx / distance,
            _truePose.Y + CleanupStepDistance * dy / distance,
            heading);
        return false;
    }

    private bool MoveAlongRoute()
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
            return false;
        }

        if (distance <= StepDistance)
        {
            _truePose = new Pose2D(target.X, target.Y, heading);
            if (_nextWaypoint == 0)
            {
                return true;
            }

            _nextWaypoint++;
            if (_nextWaypoint == _route.Length)
            {
                _nextWaypoint = 0;
            }

            return false;
        }

        _truePose = new Pose2D(
            _truePose.X + StepDistance * dx / distance,
            _truePose.Y + StepDistance * dy / distance,
            heading);
        return false;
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

    internal PointF[] GenerateScan(Pose2D pose)
    {
        var beamCount = BeamCount;
        var returns = new PointF[beamCount];
        var count = 0;
        for (var ray = 0; ray < beamCount; ray++)
        {
            var localAngle = ray * (Math.PI * 2 / beamCount);
            var worldAngle = pose.Theta + localAngle;
            var distance = CastRay(pose.X, pose.Y, Math.Cos(worldAngle), Math.Sin(worldAngle));
            if (distance < MaxRange)
            {
                // Near returns are more precise than distant ones, matching the physical lidar error.
                distance = Math.Max(0.08, distance + NextNoise(LidarRangeNoiseBase + distance * LidarRangeNoiseScale));
                returns[count++] = new PointF(
                    (float)(distance * Math.Cos(localAngle)),
                    (float)(distance * Math.Sin(localAngle)));
            }
        }

        return count == returns.Length ? returns : returns.AsSpan(0, count).ToArray();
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

    private void AddScanToMap(IReadOnlyList<PointF> scan, Pose2D pose) => _map.AddScan(scan, pose);

    internal void RebuildDistanceField() => _map.RebuildDistanceField();

    private PointF[] BuildAvoidingRoute(PointF[] route)
    {
        var planner = new ObstacleRoutePlanner(_segments, _circles);
        var expanded = new List<PointF>(route.Length * 2) { route[0] };
        for (var index = 0; index < route.Length; index++)
        {
            var from = route[index];
            var to = route[(index + 1) % route.Length];
            var leg = planner.Plan(from, to);
            // The final leg wraps back to route[0], which stays as index 0 of the cyclic route.
            var endExclusive = index == route.Length - 1 ? leg.Count - 1 : leg.Count;
            for (var pointIndex = 1; pointIndex < endExclusive; pointIndex++)
            {
                expanded.Add(leg[pointIndex]);
            }
        }

        return expanded.ToArray();
    }

    private sealed class ObstacleRoutePlanner
    {
        private const double DiagonalStep = 1.4142135623730951;
        private static readonly int[] NeighborX = [1, -1, 0, 0, 1, 1, -1, -1];
        private static readonly int[] NeighborY = [0, 0, 1, -1, 1, -1, 1, -1];

        private readonly Segment[] _segments;
        private readonly CircleObstacle[] _circles;
        private readonly double _originX;
        private readonly double _originY;
        private readonly int _width;
        private readonly int _height;
        private readonly bool[] _passable;

        public ObstacleRoutePlanner(List<Segment> segments, List<CircleObstacle> circles)
        {
            _segments = segments.ToArray();
            _circles = circles.ToArray();
            var minX = double.PositiveInfinity;
            var minY = double.PositiveInfinity;
            var maxX = double.NegativeInfinity;
            var maxY = double.NegativeInfinity;
            foreach (var segment in _segments)
            {
                minX = Math.Min(minX, Math.Min(segment.X1, segment.X2));
                minY = Math.Min(minY, Math.Min(segment.Y1, segment.Y2));
                maxX = Math.Max(maxX, Math.Max(segment.X1, segment.X2));
                maxY = Math.Max(maxY, Math.Max(segment.Y1, segment.Y2));
            }

            foreach (var circle in _circles)
            {
                minX = Math.Min(minX, circle.X - circle.Radius);
                minY = Math.Min(minY, circle.Y - circle.Radius);
                maxX = Math.Max(maxX, circle.X + circle.Radius);
                maxY = Math.Max(maxY, circle.Y + circle.Radius);
            }

            _originX = minX - RoutePlanningMargin;
            _originY = minY - RoutePlanningMargin;
            _width = Math.Max(1, (int)Math.Ceiling((maxX + RoutePlanningMargin - _originX) / RoutePlanningResolution));
            _height = Math.Max(1, (int)Math.Ceiling((maxY + RoutePlanningMargin - _originY) / RoutePlanningResolution));
            _passable = new bool[_width * _height];
            for (var y = 0; y < _height; y++)
            {
                for (var x = 0; x < _width; x++)
                {
                    _passable[y * _width + x] = DistanceToObstacle(
                        _originX + (x + 0.5) * RoutePlanningResolution,
                        _originY + (y + 0.5) * RoutePlanningResolution) > RoutePlanningClearance;
                }
            }
        }

        public List<PointF> Plan(PointF start, PointF end)
        {
            if (IsSegmentClear(start, end, RouteClearance))
            {
                return [start, end];
            }

            var startCell = FindNearestPassableCell(start);
            var endCell = FindNearestPassableCell(end);
            if (startCell < 0 || endCell < 0)
            {
                return [start, end];
            }

            var cells = FindCellPath(startCell, endCell);
            if (cells.Count == 0)
            {
                return [start, end];
            }

            var points = new List<PointF>(cells.Count + 2) { start };
            foreach (var cell in cells)
            {
                AddPoint(points, CellCenter(cell));
            }

            AddPoint(points, end);
            return Smooth(points);
        }

        private List<PointF> Smooth(List<PointF> points)
        {
            if (points.Count <= 2)
            {
                return points;
            }

            var smoothed = new List<PointF> { points[0] };
            var current = 0;
            while (current < points.Count - 1)
            {
                var next = current + 1;
                for (var candidate = points.Count - 1; candidate > next; candidate--)
                {
                    if (IsSegmentClear(points[current], points[candidate], RouteClearance))
                    {
                        next = candidate;
                        break;
                    }
                }

                smoothed.Add(points[next]);
                current = next;
            }

            return smoothed;
        }

        private static void AddPoint(List<PointF> points, PointF point)
        {
            var last = points[^1];
            var dx = point.X - last.X;
            var dy = point.Y - last.Y;
            if (dx * dx + dy * dy > 1e-8)
            {
                points.Add(point);
            }
        }

        private List<int> FindCellPath(int start, int target)
        {
            var count = _passable.Length;
            var cameFrom = new int[count];
            Array.Fill(cameFrom, -1);
            var cost = new double[count];
            Array.Fill(cost, double.PositiveInfinity);
            var closed = new bool[count];
            var open = new PriorityQueue<int, double>();
            cost[start] = 0;
            open.Enqueue(start, Heuristic(start, target));
            while (open.Count > 0)
            {
                var cell = open.Dequeue();
                if (closed[cell])
                {
                    continue;
                }

                if (cell == target)
                {
                    break;
                }

                closed[cell] = true;
                var x = cell % _width;
                var y = cell / _width;
                for (var neighbor = 0; neighbor < 8; neighbor++)
                {
                    var nextX = x + NeighborX[neighbor];
                    var nextY = y + NeighborY[neighbor];
                    if (nextX < 0 || nextX >= _width || nextY < 0 || nextY >= _height)
                    {
                        continue;
                    }

                    var next = nextY * _width + nextX;
                    if (closed[next] || !_passable[next])
                    {
                        continue;
                    }

                    if (neighbor >= 4 && (!_passable[y * _width + nextX] || !_passable[nextY * _width + x]))
                    {
                        continue;
                    }

                    var candidate = cost[cell] + (neighbor >= 4 ? DiagonalStep : 1);
                    if (candidate >= cost[next])
                    {
                        continue;
                    }

                    cost[next] = candidate;
                    cameFrom[next] = cell;
                    open.Enqueue(next, candidate + Heuristic(next, target));
                }
            }

            var path = new List<int>();
            for (var cell = target; cell >= 0; cell = cameFrom[cell])
            {
                path.Add(cell);
                if (cell == start)
                {
                    break;
                }
            }

            if (path[^1] != start)
            {
                return [];
            }

            path.Reverse();
            return path;
        }

        private double Heuristic(int cell, int target)
        {
            var dx = Math.Abs(cell % _width - target % _width);
            var dy = Math.Abs(cell / _width - target / _width);
            var diagonal = Math.Min(dx, dy);
            return Math.Max(dx, dy) - diagonal + diagonal * DiagonalStep;
        }

        private int FindNearestPassableCell(PointF point)
        {
            var centerX = (int)Math.Floor((point.X - _originX) / RoutePlanningResolution);
            var centerY = (int)Math.Floor((point.Y - _originY) / RoutePlanningResolution);
            centerX = Math.Clamp(centerX, 0, _width - 1);
            centerY = Math.Clamp(centerY, 0, _height - 1);
            var best = -1;
            var bestDistanceSquared = double.MaxValue;
            var maxRadius = Math.Max(_width, _height);
            for (var radius = 0; radius <= maxRadius && best < 0; radius++)
            {
                var minX = Math.Max(0, centerX - radius);
                var maxX = Math.Min(_width - 1, centerX + radius);
                var minY = Math.Max(0, centerY - radius);
                var maxY = Math.Min(_height - 1, centerY + radius);
                for (var y = minY; y <= maxY; y++)
                {
                    for (var x = minX; x <= maxX; x++)
                    {
                        if (radius > 0 && Math.Abs(x - centerX) != radius && Math.Abs(y - centerY) != radius)
                        {
                            continue;
                        }

                        var cell = y * _width + x;
                        if (!_passable[cell])
                        {
                            continue;
                        }

                        var dx = _originX + (x + 0.5) * RoutePlanningResolution - point.X;
                        var dy = _originY + (y + 0.5) * RoutePlanningResolution - point.Y;
                        var distanceSquared = dx * dx + dy * dy;
                        if (distanceSquared < bestDistanceSquared)
                        {
                            bestDistanceSquared = distanceSquared;
                            best = cell;
                        }
                    }
                }
            }

            return best;
        }

        private PointF CellCenter(int cell) =>
            new(
                (float)(_originX + (cell % _width + 0.5) * RoutePlanningResolution),
                (float)(_originY + (cell / _width + 0.5) * RoutePlanningResolution));

        private double DistanceToObstacle(double x, double y)
        {
            var minimum = double.PositiveInfinity;
            foreach (var segment in _segments)
            {
                var distance = Math.Sqrt(PointToSegmentDistanceSquared(
                    x, y, segment.X1, segment.Y1, segment.X2, segment.Y2));
                if (distance < minimum)
                {
                    minimum = distance;
                }
            }

            foreach (var circle in _circles)
            {
                var dx = x - circle.X;
                var dy = y - circle.Y;
                var distance = Math.Sqrt(dx * dx + dy * dy) - circle.Radius;
                if (distance < minimum)
                {
                    minimum = distance;
                }
            }

            return minimum;
        }

        private bool IsSegmentClear(PointF start, PointF end, double clearance)
        {
            var clearanceSquared = clearance * clearance;
            foreach (var segment in _segments)
            {
                if (SegmentToSegmentDistanceSquared(start.X, start.Y, end.X, end.Y, segment) < clearanceSquared)
                {
                    return false;
                }
            }

            foreach (var circle in _circles)
            {
                var radius = circle.Radius + clearance;
                if (PointToSegmentDistanceSquared(circle.X, circle.Y, start.X, start.Y, end.X, end.Y) <
                    radius * radius)
                {
                    return false;
                }
            }

            return true;
        }

        private static double SegmentToSegmentDistanceSquared(
            double ax, double ay, double bx, double by, Segment segment)
        {
            if (SegmentsIntersect(ax, ay, bx, by, segment))
            {
                return 0;
            }

            return Math.Min(
                Math.Min(
                    PointToSegmentDistanceSquared(ax, ay, segment.X1, segment.Y1, segment.X2, segment.Y2),
                    PointToSegmentDistanceSquared(bx, by, segment.X1, segment.Y1, segment.X2, segment.Y2)),
                Math.Min(
                    PointToSegmentDistanceSquared(segment.X1, segment.Y1, ax, ay, bx, by),
                    PointToSegmentDistanceSquared(segment.X2, segment.Y2, ax, ay, bx, by)));
        }

        private static bool SegmentsIntersect(
            double ax, double ay, double bx, double by, Segment segment)
        {
            var first = Cross(ax, ay, bx, by, segment.X1, segment.Y1);
            var second = Cross(ax, ay, bx, by, segment.X2, segment.Y2);
            var third = Cross(segment.X1, segment.Y1, segment.X2, segment.Y2, ax, ay);
            var fourth = Cross(segment.X1, segment.Y1, segment.X2, segment.Y2, bx, by);
            return ((first > 0 && second < 0) || (first < 0 && second > 0)) &&
                   ((third > 0 && fourth < 0) || (third < 0 && fourth > 0));
        }

        private static double Cross(double ax, double ay, double bx, double by, double cx, double cy) =>
            (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);

        private static double PointToSegmentDistanceSquared(
            double px, double py, double x1, double y1, double x2, double y2)
        {
            var dx = x2 - x1;
            var dy = y2 - y1;
            var lengthSquared = dx * dx + dy * dy;
            if (lengthSquared <= 1e-12)
            {
                var offsetX = px - x1;
                var offsetY = py - y1;
                return offsetX * offsetX + offsetY * offsetY;
            }

            var progress = Math.Clamp(((px - x1) * dx + (py - y1) * dy) / lengthSquared, 0, 1);
            var distanceX = px - (x1 + progress * dx);
            var distanceY = py - (y1 + progress * dy);
            return distanceX * distanceX + distanceY * distanceY;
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
            case SimulatedMap.CorridorRooms:
                AddSegment(-5, 1, -4.05, 1);
                AddSegment(-3.15, 1, -0.45, 1);
                AddSegment(0.45, 1, 2.95, 1);
                AddSegment(3.85, 1, 5, 1);
                AddSegment(-5, -1, -3.75, -1);
                AddSegment(-2.85, -1, -0.05, -1);
                AddSegment(0.85, -1, 3.05, -1);
                AddSegment(3.95, -1, 5, -1);
                AddSegment(-1.8, 1, -1.8, 4);
                AddSegment(1.8, 1, 1.8, 4);
                AddSegment(-1.4, -4, -1.4, -1);
                AddSegment(2.0, -4, 2.0, -1);
                AddRectangle(-4.6, 2.9, -3.9, 3.6);
                _circles.Add(new CircleObstacle(-2.4, 3.2, 0.4));
                AddRectangle(-0.9, 3.0, 0.9, 3.5);
                AddRectangle(-1.6, 1.4, -1.0, 2.1);
                _circles.Add(new CircleObstacle(1.2, 2.2, 0.35));
                AddRectangle(2.1, 2.4, 2.7, 3.5);
                _circles.Add(new CircleObstacle(4.1, 1.9, 0.4));
                AddRectangle(-4.7, -3.5, -4.0, -2.2);
                _circles.Add(new CircleObstacle(-2.2, -2.6, 0.4));
                AddRectangle(0.9, -3.6, 1.6, -2.8);
                AddRectangle(-1.1, -3.7, -0.2, -3.4);
                _circles.Add(new CircleObstacle(-0.9, -2.3, 0.35));
                _circles.Add(new CircleObstacle(2.6, -2.4, 0.4));
                AddRectangle(4.2, -3.4, 4.8, -2.1);
                _circles.Add(new CircleObstacle(1.0, 0.45, 0.3));
                _circles.Add(new CircleObstacle(-2.0, 0.45, 0.28));
                _circles.Add(new CircleObstacle(2.2, -0.45, 0.28));
                break;
            case SimulatedMap.Maze:
                AddSegment(-5, 1.2, 2.0, 1.2);
                AddSegment(-2.0, -1.2, 5, -1.2);
                AddSegment(-1.2, 1.2, -1.2, 2.6);
                AddSegment(0.5, 1.2, 0.5, 0.2);
                AddSegment(-2.5, -1.2, -2.5, -0.2);
                AddSegment(1.2, -4, 1.2, -2.6);
                _circles.Add(new CircleObstacle(-2.5, 1.8, 0.4));
                AddRectangle(0.8, 2.2, 2.0, 2.7);
                _circles.Add(new CircleObstacle(2.6, 1.8, 0.35));
                _circles.Add(new CircleObstacle(2.2, 0.6, 0.35));
                _circles.Add(new CircleObstacle(-0.5, 0.75, 0.25));
                _circles.Add(new CircleObstacle(-3.0, -2.7, 0.35));
                AddRectangle(2.0, -1.8, 3.3, -1.4);
                _circles.Add(new CircleObstacle(2.4, -3.2, 0.4));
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
    IslandRoom,
    CorridorRooms,
    Maze
}
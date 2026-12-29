using System.Drawing;

namespace LidarSlamDemo;

internal sealed class SlamSimulator
{
    private const double MaxRange = 6.5;
    private const double MatchDistance = 0.55;
    private const double MatchDistanceSquared = MatchDistance * MatchDistance;
    private const double WallMergeDistance = 0.05;
    private const double WallMergeDistanceSquared = WallMergeDistance * WallMergeDistance;
    private const double WallCorrectionRangeRatio = 0.75;
    private const double WallCorrectionRangeScale = 0.02;
    private const double WallCorrectionMaxDistance = 0.12;
    private const byte MaxCellConfidence = 6;
    private const byte FixedWallConfidence = 3;
    private const double FreeSpaceEndpointClearance = 0.25;
    private const double FreeSpaceEndpointClearanceSquared = FreeSpaceEndpointClearance * FreeSpaceEndpointClearance;
    private const double DistanceTransformFar = 1e9;
    private const double DistanceCellLimit = 485;
    internal const double GridResolution = 0.025;
    internal const double GridOriginX = -7;
    internal const double GridOriginY = -6;
    internal const int GridWidth = 561;
    internal const int GridHeight = 481;
    private const double StepDistance = 0.045;
    private const double LidarRangeNoiseBase = 0.001;
    private const double LidarRangeNoiseScale = 0.002;
    private const double TurnAngle = 0.09;
    private const double CleanupStepDistance = 0.1;
    private const double CleanupTurnAngle = Math.PI / 12;
    private static readonly int MatchRadiusCells = (int)Math.Ceiling(MatchDistance / GridResolution);
    private static readonly int WallCorrectionRadiusCells = (int)Math.Ceiling(WallCorrectionMaxDistance / GridResolution);
    private static readonly int[] DistanceSquaredOffsets = CreateDistanceSquaredOffsets();

    private static int[] CreateDistanceSquaredOffsets()
    {
        var offsets = new int[MatchRadiusCells * 2 + 1];
        for (var i = 0; i < offsets.Length; i++)
        {
            var offset = i - MatchRadiusCells;
            offsets[i] = offset * offset;
        }

        return offsets;
    }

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
    private readonly List<PointF> _mapPoints = [];
    private readonly List<PointF> _wallPoints = [];
    private readonly List<PointF> _temporaryPoints = [];
    private readonly List<int> _occupiedCells = [];
    private readonly byte[] _confidence = new byte[GridWidth * GridHeight];
    // Smallest beam range that has supported each cell; closer beams are more precise and can correct it.
    private readonly float[] _cellRange = new float[GridWidth * GridHeight];
    private readonly int[] _lastHitStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastFreeStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastCreditedStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastAddedStamp = new int[GridWidth * GridHeight];
    private readonly List<int> _laserCells = new(GridWidth * GridHeight);
    private readonly bool[] _seenLaserCells = new bool[GridWidth * GridHeight];
    private readonly Random _random = new(41);
    private readonly double[] _mapDistances = new double[GridWidth * GridHeight];
    private readonly double[] _distanceTransform = new double[GridWidth * GridHeight];
    private readonly double[] _distanceTransformTransposed = new double[GridHeight * GridWidth];
    private readonly double[] _mapDistancesTransposed = new double[GridHeight * GridWidth];
    private readonly int[] _processedStamp = new int[GridWidth * GridHeight];
    private readonly List<int> _addedCells = [];
    private int[] _endpointX = new int[LidarBeamSettings.MaxBeamCount];
    private int[] _endpointY = new int[LidarBeamSettings.MaxBeamCount];
    private float[] _endpointRange = new float[LidarBeamSettings.MaxBeamCount];
    private bool _mapListsDirty;
    private int _removedMinX;
    private int _removedMinY;
    private int _removedMaxX;
    private int _removedMaxY;
    private int _scanStamp;

    private DistanceLineScratch? _columnScratch;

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
    public IReadOnlyList<PointF> MapPoints => _mapPoints;
    public IReadOnlyList<PointF> WallPoints => _wallPoints;
    public int WallRevision { get; private set; }
    public IReadOnlyList<PointF> TemporaryPoints => _temporaryPoints;
    public int RemovedObstacleCells { get; private set; }
    public IReadOnlyList<int> LaserCells => _laserCells;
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

        var walls = new List<int>();
        var temporary = new List<int>();
        foreach (var index in _occupiedCells)
        {
            if (_confidence[index] >= FixedWallConfidence)
            {
                walls.Add(index);
            }
            else
            {
                temporary.Add(index);
            }
        }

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
            WallCells = walls.ToArray(),
            TemporaryCells = temporary.ToArray(),
            LaserCells = _laserCells.ToArray(),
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

        Array.Clear(_confidence);
        Array.Clear(_cellRange);
        Array.Clear(_lastHitStamp);
        Array.Clear(_lastFreeStamp);
        Array.Clear(_lastCreditedStamp);
        Array.Clear(_lastAddedStamp);
        _occupiedCells.Clear();
        _mapPoints.Clear();
        _wallPoints.Clear();
        _temporaryPoints.Clear();
        RemovedObstacleCells = 0;
        foreach (var index in saved.WallCells)
        {
            _confidence[index] = MaxCellConfidence;
            _occupiedCells.Add(index);
        }

        foreach (var index in saved.TemporaryCells ?? [])
        {
            if (_confidence[index] != 0)
            {
                continue;
            }

            _confidence[index] = 1;
            _occupiedCells.Add(index);
        }

        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        foreach (var index in saved.LaserCells)
        {
            _seenLaserCells[index] = true;
            _laserCells.Add(index);
        }

        RebuildMapLists();
        _mapListsDirty = false;
        _addedCells.Clear();
        RebuildDistanceField();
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
        _mapPoints.Clear();
        _wallPoints.Clear();
        WallRevision++;
        _temporaryPoints.Clear();
        _occupiedCells.Clear();
        Array.Clear(_confidence);
        Array.Clear(_cellRange);
        Array.Clear(_lastHitStamp);
        Array.Clear(_lastFreeStamp);
        Array.Clear(_lastCreditedStamp);
        Array.Clear(_lastAddedStamp);
        RemovedObstacleCells = 0;
        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        Array.Fill(_mapDistances, MatchDistanceSquared);
        _mapListsDirty = false;
        _addedCells.Clear();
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
        _mapPoints.Clear();
        _wallPoints.Clear();
        WallRevision++;
        _temporaryPoints.Clear();
        _occupiedCells.Clear();
        Array.Clear(_confidence);
        Array.Clear(_cellRange);
        Array.Clear(_lastHitStamp);
        Array.Clear(_lastFreeStamp);
        Array.Clear(_lastCreditedStamp);
        Array.Clear(_lastAddedStamp);
        RemovedObstacleCells = 0;
        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        Array.Fill(_mapDistances, MatchDistanceSquared);
        _mapListsDirty = false;
        _addedCells.Clear();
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
        var located = ScanLocalizer.TryLocate(scan, prediction, _mapDistances, out var estimatedPose, out var error);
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
        var located = ScanLocalizer.TryLocate(scan, prediction, _mapDistances, out var estimatedPose, out var error);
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
        var located = ScanLocalizer.TryLocate(scan, prediction, _mapDistances, out var estimatedPose, out var error);
        if (!located)
        {
            located = ScanLocalizer.TryLocate(
                scan, EstimatedPose, _mapDistances, out estimatedPose, out error);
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

    private void AddScanToMap(IReadOnlyList<PointF> scan, Pose2D pose)
    {
        var stamp = ++_scanStamp;
        _addedCells.Clear();
        var c = Math.Cos(pose.Theta);
        var s = Math.Sin(pose.Theta);
        var originX = (int)Math.Round((pose.X - GridOriginX) / GridResolution);
        var originY = (int)Math.Round((pose.Y - GridOriginY) / GridResolution);
        var count = scan.Count;
        if (_endpointX.Length < count)
        {
            var capacity = Math.Max(count, _endpointX.Length * 2);
            _endpointX = new int[capacity];
            _endpointY = new int[capacity];
            _endpointRange = new float[capacity];
        }

        for (var i = 0; i < count; i++)
        {
            var point = scan[i];
            var worldX = pose.X + c * point.X - s * point.Y;
            var worldY = pose.Y + s * point.X + c * point.Y;
            var x = (int)Math.Round((worldX - GridOriginX) / GridResolution);
            var y = (int)Math.Round((worldY - GridOriginY) / GridResolution);
            _endpointX[i] = x;
            _endpointY[i] = y;
            _endpointRange[i] = (float)Math.Sqrt(point.X * point.X + point.Y * point.Y);
            if (x >= 0 && x < GridWidth && y >= 0 && y < GridHeight)
            {
                _lastHitStamp[y * GridWidth + x] = stamp;
            }
        }

        var added = false;
        for (var i = 0; i < count; i++)
        {
            var endpointX = _endpointX[i];
            var endpointY = _endpointY[i];
            if (endpointX < 0 || endpointX >= GridWidth || endpointY < 0 || endpointY >= GridHeight)
            {
                continue;
            }

            var index = endpointY * GridWidth + endpointX;
            if (_processedStamp[index] == stamp)
            {
                continue;
            }

            _processedStamp[index] = stamp;
            var range = _endpointRange[i];

            if (_confidence[index] > 0)
            {
                CreditHit(index, stamp);
                UpdateCellRange(index, range);
                continue;
            }

            var corrected = TryCorrectWall(endpointX, endpointY, range, stamp);
            if (corrected != 0)
            {
                _confidence[index] = corrected;
                _cellRange[index] = range;
                _occupiedCells.Add(index);
                _addedCells.Add(index);
                _lastHitStamp[index] = stamp;
                _lastCreditedStamp[index] = stamp;
                _lastAddedStamp[index] = stamp;
                added = true;
                continue;
            }

            // Hits just beside an existing surface reinforce it instead of creating a duplicate cell.
            // Cells added by this same scan stay distinct so measurements 2.5 cm apart keep their detail.
            var nearby = FindNearbyOccupiedCell(endpointX, endpointY, stamp);
            if (nearby >= 0)
            {
                CreditHit(nearby, stamp);
                continue;
            }

            if (_mapDistances[index] <= WallMergeDistanceSquared + 1e-6)
            {
                continue;
            }

            _confidence[index] = 1;
            _cellRange[index] = range;
            _occupiedCells.Add(index);
            _addedCells.Add(index);
            _lastHitStamp[index] = stamp;
            _lastCreditedStamp[index] = stamp;
            _lastAddedStamp[index] = stamp;
            added = true;
        }

        for (var i = 0; i < count; i++)
        {
            AddLaserCells(originX, originY, _endpointX[i], _endpointY[i], stamp);
        }

        var removed = false;
        if (_mapListsDirty)
        {
            removed = RebuildMapLists();
            _mapListsDirty = false;
        }
        else if (added)
        {
            AppendAddedCellsToMapLists();
        }

        if (removed)
        {
            if (!RebuildDistanceFieldForRemovedCells() && added)
            {
                UpdateDistanceFieldForAddedCells();
            }
        }
        else if (added)
        {
            UpdateDistanceFieldForAddedCells();
        }
    }

    private void AppendAddedCellsToMapLists()
    {
        foreach (var index in _addedCells)
        {
            if (_confidence[index] == 0)
            {
                continue;
            }

            var x = index % GridWidth;
            var y = index / GridWidth;
            var point = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mapPoints.Add(point);
            if (_confidence[index] >= FixedWallConfidence)
            {
                _wallPoints.Add(point);
                WallRevision++;
            }
            else
            {
                _temporaryPoints.Add(point);
            }
        }
    }

    // Adding a site can only lower distances within MatchDistance, so the full transform is not needed.
    private void UpdateDistanceFieldForAddedCells()
    {
        if (_addedCells.Count == 0)
        {
            return;
        }

        var offsets = DistanceSquaredOffsets;
        foreach (var index in _addedCells)
        {
            var centerX = index % GridWidth;
            var centerY = index / GridWidth;
            var minX = Math.Max(0, centerX - MatchRadiusCells);
            var maxX = Math.Min(GridWidth - 1, centerX + MatchRadiusCells);
            var minY = Math.Max(0, centerY - MatchRadiusCells);
            var maxY = Math.Min(GridHeight - 1, centerY + MatchRadiusCells);
            for (var y = minY; y <= maxY; y++)
            {
                var dy = y - centerY;
                var dySquared = dy * dy;
                if (dySquared * GridResolution * GridResolution >= MatchDistanceSquared)
                {
                    continue;
                }

                var rowStart = y * GridWidth;
                for (var x = minX; x <= maxX; x++)
                {
                    var distance =
                        (offsets[x - centerX + MatchRadiusCells] + dySquared) * GridResolution * GridResolution;
                    var position = rowStart + x;
                    if (distance < _mapDistances[position])
                    {
                        _mapDistances[position] = distance;
                    }
                }
            }
        }
    }

    // Removing a cell can only raise distances within MatchDistance of it, so only that area is recomputed.
    // Returns true when the full distance field was rebuilt instead of the local region.
    private bool RebuildDistanceFieldForRemovedCells()
    {
        if (_occupiedCells.Count == 0)
        {
            Array.Fill(_mapDistances, MatchDistanceSquared);
            return true;
        }

        var margin = MatchRadiusCells;
        var updateX0 = Math.Max(0, _removedMinX - margin);
        var updateX1 = Math.Min(GridWidth - 1, _removedMaxX + margin);
        var updateY0 = Math.Max(0, _removedMinY - margin);
        var updateY1 = Math.Min(GridHeight - 1, _removedMaxY + margin);
        var regionX0 = Math.Max(0, _removedMinX - 2 * margin);
        var regionX1 = Math.Min(GridWidth - 1, _removedMaxX + 2 * margin);
        var regionY0 = Math.Max(0, _removedMinY - 2 * margin);
        var regionY1 = Math.Min(GridHeight - 1, _removedMaxY + 2 * margin);
        var regionWidth = regionX1 - regionX0 + 1;
        var regionHeight = regionY1 - regionY0 + 1;
        if (regionWidth * regionHeight > GridWidth * GridHeight / 2)
        {
            RebuildDistanceField();
            return true;
        }

        // The row pass is the 1D squared distance to the nearest occupied cell of each row in the region.
        for (var y = regionY0; y <= regionY1; y++)
        {
            var rowStart = y * GridWidth;
            var last = -1;
            for (var x = regionX0; x <= regionX1; x++)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                    _distanceTransform[rowStart + x] = 0;
                }
                else if (last >= 0)
                {
                    var distance = x - last;
                    _distanceTransform[rowStart + x] = distance * distance;
                }
                else
                {
                    _distanceTransform[rowStart + x] = DistanceTransformFar;
                }
            }

            last = -1;
            for (var x = regionX1; x >= regionX0; x--)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                }
                else if (last >= 0)
                {
                    var distance = last - x;
                    var value = distance * distance;
                    if (value < _distanceTransform[rowStart + x])
                    {
                        _distanceTransform[rowStart + x] = value;
                    }
                }
            }
        }

        var scratch = _columnScratch ??= new DistanceLineScratch(GridHeight);
        for (var x = updateX0; x <= updateX1; x++)
        {
            var input = scratch.Input;
            for (var y = 0; y < regionHeight; y++)
            {
                input[y] = _distanceTransform[(regionY0 + y) * GridWidth + x];
            }

            TransformDistanceLine(input, regionHeight, scratch.Output, scratch.V, scratch.Z);
            var output = scratch.Output;
            for (var y = updateY0; y <= updateY1; y++)
            {
                var distance = output[y - regionY0] * GridResolution * GridResolution;
                _mapDistances[y * GridWidth + x] = distance > MatchDistanceSquared ? MatchDistanceSquared : distance;
            }
        }

        return false;
    }

    // Closer beams measure the same wall more accurately, so they reposition walls
    // that were defined by more distant beams instead of merely reinforcing them.
    private byte TryCorrectWall(int targetX, int targetY, double range, int stamp)
    {
        var bestCandidate = -1;
        var bestDistance = double.PositiveInfinity;
        var minY = Math.Max(0, targetY - WallCorrectionRadiusCells);
        var maxY = Math.Min(GridHeight - 1, targetY + WallCorrectionRadiusCells);
        var minX = Math.Max(0, targetX - WallCorrectionRadiusCells);
        var maxX = Math.Min(GridWidth - 1, targetX + WallCorrectionRadiusCells);
        for (var y = minY; y <= maxY; y++)
        {
            var dy = (y - targetY) * GridResolution;
            var dySquared = dy * dy;
            var rowStart = y * GridWidth;
            for (var x = minX; x <= maxX; x++)
            {
                var candidate = rowStart + x;
                if (_confidence[candidate] == 0 ||
                    _lastAddedStamp[candidate] == stamp ||
                    _lastHitStamp[candidate] == stamp)
                {
                    continue;
                }

                var definingRange = _cellRange[candidate];
                if (definingRange <= 0f || range >= definingRange * WallCorrectionRangeRatio)
                {
                    continue;
                }

                var gate = Math.Min(
                    WallCorrectionMaxDistance,
                    Math.Max(WallMergeDistance, definingRange * WallCorrectionRangeScale));
                var dx = (x - targetX) * GridResolution;
                var distance = dx * dx + dySquared;
                if (distance > gate * gate || distance >= bestDistance)
                {
                    continue;
                }

                bestDistance = distance;
                bestCandidate = candidate;
            }
        }

        if (bestCandidate < 0)
        {
            return 0;
        }

        var mergedConfidence = _confidence[bestCandidate];
        var mergeRadius = (int)Math.Ceiling(WallMergeDistance / GridResolution);
        var mergeMinY = Math.Max(0, targetY - mergeRadius);
        var mergeMaxY = Math.Min(GridHeight - 1, targetY + mergeRadius);
        var mergeMinX = Math.Max(0, targetX - mergeRadius);
        var mergeMaxX = Math.Min(GridWidth - 1, targetX + mergeRadius);
        for (var y = mergeMinY; y <= mergeMaxY; y++)
        {
            var dy = (y - targetY) * GridResolution;
            var dySquared = dy * dy;
            var rowStart = y * GridWidth;
            for (var x = mergeMinX; x <= mergeMaxX; x++)
            {
                var candidate = rowStart + x;
                if (_confidence[candidate] == 0 ||
                    _lastAddedStamp[candidate] == stamp ||
                    _lastHitStamp[candidate] == stamp)
                {
                    continue;
                }

                var definingRange = _cellRange[candidate];
                if (definingRange <= 0f || range >= definingRange * WallCorrectionRangeRatio)
                {
                    continue;
                }

                var dx = (x - targetX) * GridResolution;
                if (dx * dx + dySquared > WallMergeDistanceSquared + 1e-6)
                {
                    continue;
                }

                if (_confidence[candidate] > mergedConfidence)
                {
                    mergedConfidence = _confidence[candidate];
                }

                _confidence[candidate] = 0;
            }
        }

        if (_confidence[bestCandidate] != 0)
        {
            if (_confidence[bestCandidate] > mergedConfidence)
            {
                mergedConfidence = _confidence[bestCandidate];
            }

            _confidence[bestCandidate] = 0;
        }

        _mapListsDirty = true;
        return mergedConfidence;
    }

    private void UpdateCellRange(int index, double range)
    {
        var stored = _cellRange[index];
        if (stored <= 0f || range < stored)
        {
            _cellRange[index] = (float)range;
        }
    }

    private void CreditHit(int index, int stamp)
    {
        _lastHitStamp[index] = stamp;
        if (_lastCreditedStamp[index] == stamp)
        {
            return;
        }

        _lastCreditedStamp[index] = stamp;
        if (_confidence[index] < MaxCellConfidence)
        {
            if (_confidence[index] == FixedWallConfidence - 1)
            {
                _mapListsDirty = true;
            }

            _confidence[index]++;
        }
    }

    private int FindNearbyOccupiedCell(int x, int y, int stamp)
    {
        var radius = (int)Math.Ceiling(WallMergeDistance / GridResolution);
        var bestIndex = -1;
        var bestDistance = WallMergeDistanceSquared + 1e-6;
        for (var ny = Math.Max(0, y - radius); ny <= Math.Min(GridHeight - 1, y + radius); ny++)
        {
            for (var nx = Math.Max(0, x - radius); nx <= Math.Min(GridWidth - 1, x + radius); nx++)
            {
                var candidate = ny * GridWidth + nx;
                if (_confidence[candidate] == 0 || _lastAddedStamp[candidate] == stamp)
                {
                    continue;
                }

                var dx = (nx - x) * GridResolution;
                var dy = (ny - y) * GridResolution;
                var distance = dx * dx + dy * dy;
                if (distance <= bestDistance)
                {
                    bestDistance = distance;
                    bestIndex = candidate;
                }
            }
        }

        return bestIndex;
    }

    private void AddLaserCells(int x, int y, int endX, int endY, int stamp)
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
                if (!_seenLaserCells[index])
                {
                    _seenLaserCells[index] = true;
                    _laserCells.Add(index);
                }

                if (_confidence[index] > 0 &&
                    _lastHitStamp[index] != stamp &&
                    _lastFreeStamp[index] != stamp)
                {
                    var clearanceX = (endX - x) * GridResolution;
                    var clearanceY = (endY - y) * GridResolution;
                    if (clearanceX * clearanceX + clearanceY * clearanceY > FreeSpaceEndpointClearanceSquared)
                    {
                        _lastFreeStamp[index] = stamp;
                        var confidence = _confidence[index];
                        _confidence[index] = (byte)(confidence - 1);
                        if (confidence == FixedWallConfidence || confidence == 1)
                        {
                            _mapListsDirty = true;
                        }
                    }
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

    private bool RebuildMapLists()
    {
        var write = 0;
        var removed = 0;
        var removedMinX = int.MaxValue;
        var removedMinY = int.MaxValue;
        var removedMaxX = -1;
        var removedMaxY = -1;
        for (var read = 0; read < _occupiedCells.Count; read++)
        {
            var index = _occupiedCells[read];
            if (_confidence[index] == 0)
            {
                removed++;
                var x = index % GridWidth;
                var y = index / GridWidth;
                if (x < removedMinX)
                {
                    removedMinX = x;
                }

                if (x > removedMaxX)
                {
                    removedMaxX = x;
                }

                if (y < removedMinY)
                {
                    removedMinY = y;
                }

                if (y > removedMaxY)
                {
                    removedMaxY = y;
                }

                continue;
            }

            _occupiedCells[write++] = index;
        }

        if (write < _occupiedCells.Count)
        {
            _occupiedCells.RemoveRange(write, _occupiedCells.Count - write);
        }

        if (removed > 0)
        {
            _removedMinX = removedMinX;
            _removedMinY = removedMinY;
            _removedMaxX = removedMaxX;
            _removedMaxY = removedMaxY;
        }

        RemovedObstacleCells += removed;
        _mapPoints.Clear();
        _wallPoints.Clear();
        WallRevision++;
        _temporaryPoints.Clear();
        foreach (var index in _occupiedCells)
        {
            var x = index % GridWidth;
            var y = index / GridWidth;
            var point = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mapPoints.Add(point);
            if (_confidence[index] >= FixedWallConfidence)
            {
                _wallPoints.Add(point);
            }
            else
            {
                _temporaryPoints.Add(point);
            }
        }

        return removed > 0;
    }

    internal void RebuildDistanceField()
    {
        if (_occupiedCells.Count == 0)
        {
            Array.Fill(_mapDistances, MatchDistanceSquared);
            return;
        }

        // The row pass is the 1D squared distance to the nearest occupied cell of each row.
        for (var y = 0; y < GridHeight; y++)
        {
            var rowStart = y * GridWidth;
            var last = -1;
            for (var x = 0; x < GridWidth; x++)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                    _distanceTransform[rowStart + x] = 0;
                }
                else if (last >= 0)
                {
                    var distance = x - last;
                    _distanceTransform[rowStart + x] = distance * distance;
                }
                else
                {
                    _distanceTransform[rowStart + x] = DistanceTransformFar;
                }
            }

            last = -1;
            for (var x = GridWidth - 1; x >= 0; x--)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                }
                else if (last >= 0)
                {
                    var distance = last - x;
                    var value = distance * distance;
                    if (value < _distanceTransform[rowStart + x])
                    {
                        _distanceTransform[rowStart + x] = value;
                    }
                }
            }
        }

        TransposeBlocks(_distanceTransform, _distanceTransformTransposed, GridWidth, GridHeight);

        var scratch = _columnScratch ??= new DistanceLineScratch(GridHeight);
        for (var x = 0; x < GridWidth; x++)
        {
            var lineStart = x * GridHeight;
            Array.Copy(_distanceTransformTransposed, lineStart, scratch.Input, 0, GridHeight);
            TransformDistanceLine(scratch.Input, GridHeight, scratch.Output, scratch.V, scratch.Z);
            var output = scratch.Output;
            for (var y = 0; y < GridHeight; y++)
            {
                var distance = output[y] * GridResolution * GridResolution;
                _mapDistancesTransposed[lineStart + y] = distance > MatchDistanceSquared ? MatchDistanceSquared : distance;
            }
        }

        TransposeBlocks(_mapDistancesTransposed, _mapDistances, GridHeight, GridWidth);
    }

    // Copies in tiles so both the read and the write stay cache friendly.
    private static void TransposeBlocks(double[] source, double[] destination, int width, int height)
    {
        const int block = 32;
        for (var y0 = 0; y0 < height; y0 += block)
        {
            var yEnd = Math.Min(y0 + block, height);
            for (var x0 = 0; x0 < width; x0 += block)
            {
                var xEnd = Math.Min(x0 + block, width);
                for (var y = y0; y < yEnd; y++)
                {
                    var rowStart = y * width;
                    for (var x = x0; x < xEnd; x++)
                    {
                        destination[x * height + y] = source[rowStart + x];
                    }
                }
            }
        }
    }

    private static void TransformDistanceLine(
        double[] input, int count, double[] output, int[] transformV, double[] transformZ)
    {
        var k = -1;
        for (var q = 0; q < count; q++)
        {
            var value = input[q];
            // Results above the clamp limit are indistinguishable, so those parabolas can be skipped.
            if (value > DistanceCellLimit)
            {
                continue;
            }

            if (k < 0)
            {
                k = 0;
                transformV[0] = q;
                transformZ[0] = double.NegativeInfinity;
                transformZ[1] = double.PositiveInfinity;
                continue;
            }

            var qTerm = value + (double)q * q;
            double intersection;
            while (true)
            {
                var r = transformV[k];
                intersection = (qTerm - (input[r] + (double)r * r)) / (2.0 * (q - r));
                if (intersection <= transformZ[k])
                {
                    k--;
                }
                else
                {
                    break;
                }
            }

            k++;
            transformV[k] = q;
            transformZ[k] = intersection;
            transformZ[k + 1] = double.PositiveInfinity;
        }

        if (k < 0)
        {
            Array.Fill(output, DistanceTransformFar, 0, count);
            return;
        }

        k = 0;
        for (var q = 0; q < count; q++)
        {
            while (transformZ[k + 1] < q)
            {
                k++;
            }

            var r = transformV[k];
            var difference = q - r;
            output[q] = difference * difference + input[r];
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

    private sealed class DistanceLineScratch
    {
        public DistanceLineScratch(int length)
        {
            Input = new double[length];
            Output = new double[length];
            V = new int[length];
            Z = new double[length + 1];
        }

        public double[] Input { get; }
        public double[] Output { get; }
        public int[] V { get; }
        public double[] Z { get; }
    }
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
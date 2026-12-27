using System.Drawing;

namespace LidarSlamDemo;

internal enum RobotCommand
{
    Forward,
    TurnLeft,
    TurnRight,
    Back
}

internal static class RobotCommandProtocol
{
    public const string Forward = "FRENTE";
    public const string TurnLeft = "ESQUERDA";
    public const string TurnRight = "DIREITA";
    public const string Back = "VOLTAR";

    public static string ToWire(RobotCommand command) => command switch
    {
        RobotCommand.Forward => Forward,
        RobotCommand.TurnLeft => TurnLeft,
        RobotCommand.TurnRight => TurnRight,
        RobotCommand.Back => Back,
        _ => throw new ArgumentOutOfRangeException(nameof(command))
    };
}

internal enum NavigationPhase
{
    Inactive,
    Exploring,
    Returning,
    Completed,
    Aborted
}

internal readonly record struct NavigationInput(
    Pose2D Pose,
    IReadOnlyList<PointF> Scan,
    IReadOnlyList<PointF> MapPoints,
    IReadOnlyList<int> LaserCells,
    bool IsAwaitingAlignment,
    bool IsLocalizationLost);

// Drives the robot over the serial link using only the LIDAR map and pose:
// explores the reachable free space looking for frontier cells and, once none is left,
// follows the mapped free space back to the origin (0, 0), where the alignment started.
internal sealed class AutonomousNavigator
{
    private const int CellsPerCoarse = 4;
    private const double CoarseResolution = CellsPerCoarse * SlamSimulator.GridResolution;
    private static readonly int CoarseWidth = (SlamSimulator.GridWidth + CellsPerCoarse - 1) / CellsPerCoarse;
    private static readonly int CoarseHeight = (SlamSimulator.GridHeight + CellsPerCoarse - 1) / CellsPerCoarse;
    private const double ObstacleClearance = 0.25;
    private const double TurnTolerance = Math.PI / 15;
    private const double FrontClearance = 0.26;
    private const double FrontHalfAngle = Math.PI / 9;
    private const double SideHalfAngle = Math.PI / 4;
    private const double TrappedClearance = 0.15;
    private const double OriginArrivalDistance = 0.2;
    private const double OriginFallbackDistance = 0.35;
    private const double MotionTolerance = 0.02;
    private const double TurnProgressTolerance = 0.02;
    private const int MaxLostScans = 12;
    private const int MaxPendingScans = 6;
    private const int MaxRecoveryAttempts = 3;
    private const int MaxExploreCommands = 4000;
    private const int LookaheadCells = 6;

    private readonly bool[] _knownFree = new bool[CoarseWidth * CoarseHeight];
    private readonly bool[] _blocked = new bool[CoarseWidth * CoarseHeight];
    private readonly bool[] _visited = new bool[CoarseWidth * CoarseHeight];
    private readonly int[] _parent = new int[CoarseWidth * CoarseHeight];
    private readonly List<int> _path = [];
    private readonly Queue<int> _queue = new();
    private RobotCommand? _pendingCommand;
    private Pose2D _pendingPose;
    private int _exploreCommands;
    private int _lostScans;
    private int _pendingScans;
    private int _recoveryAttempts;

    public NavigationPhase Phase { get; private set; } = NavigationPhase.Inactive;
    public bool IsActive => Phase is NavigationPhase.Exploring or NavigationPhase.Returning;
    public string Status { get; private set; } = "Navegação autônoma: parada";

    public void Start()
    {
        Phase = NavigationPhase.Exploring;
        _pendingCommand = null;
        _exploreCommands = 0;
        _lostScans = 0;
        _pendingScans = 0;
        _recoveryAttempts = 0;
        Status = "Navegação autônoma: aguardando canto de 90°";
    }

    public void Stop()
    {
        Phase = NavigationPhase.Inactive;
        _pendingCommand = null;
        Status = "Navegação autônoma: parada";
    }

    public RobotCommand? Update(NavigationInput input)
    {
        if (!IsActive)
        {
            return null;
        }

        if (input.IsAwaitingAlignment)
        {
            Status = "Navegação autônoma: aguardando canto de 90°";
            return null;
        }

        if (input.IsLocalizationLost)
        {
            _pendingCommand = null;
            _pendingScans = 0;
            _lostScans++;
            if (_lostScans > MaxLostScans)
            {
                Abort("localização perdida");
                return null;
            }

            Status = "Navegação autônoma: pausada (localização perdida)";
            return null;
        }

        _lostScans = 0;

        if (Phase == NavigationPhase.Returning && OriginDistance(input.Pose) <= OriginArrivalDistance)
        {
            Complete();
            return null;
        }

        if (_pendingCommand is RobotCommand pending && !CommandCompleted(pending, _pendingPose, input.Pose))
        {
            _pendingScans++;
            if (_pendingScans < MaxPendingScans)
            {
                Status = $"{PhaseName()}: aguardando o robô executar {RobotCommandProtocol.ToWire(pending)}";
                return null;
            }

            _pendingScans = 0;
            if (++_recoveryAttempts > MaxRecoveryAttempts)
            {
                Abort("o robô não respondeu aos comandos");
                return null;
            }

            return Issue(RecoveryCommand(_recoveryAttempts), input.Pose);
        }

        _pendingCommand = null;
        _pendingScans = 0;
        _recoveryAttempts = 0;

        BuildCoarseMap(input);

        var startX = Math.Clamp(
            (int)Math.Floor((input.Pose.X - SlamSimulator.GridOriginX) / CoarseResolution),
            0, CoarseWidth - 1);
        var startY = Math.Clamp(
            (int)Math.Floor((input.Pose.Y - SlamSimulator.GridOriginY) / CoarseResolution),
            0, CoarseHeight - 1);
        var start = startY * CoarseWidth + startX;
        var frontier = -1;
        var exploring = Phase == NavigationPhase.Exploring && _exploreCommands < MaxExploreCommands;
        SearchReachable(start, ref frontier, exploring);

        List<int> path;
        if (exploring && frontier >= 0)
        {
            path = BuildPath(start, frontier);
        }
        else
        {
            Phase = NavigationPhase.Returning;
            var goal = start;
            var bestDistance = CellDistanceToOrigin(start);
            for (var cell = 0; cell < _visited.Length; cell++)
            {
                if (!_visited[cell] || !Passable(cell))
                {
                    continue;
                }

                var distance = CellDistanceToOrigin(cell);
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    goal = cell;
                }
            }

            path = BuildPath(start, goal);
            if (path.Count == 1)
            {
                if (OriginDistance(input.Pose) <= OriginFallbackDistance)
                {
                    Complete();
                }
                else
                {
                    Abort("não há rota livre até a origem");
                }

                return null;
            }
        }

        PointF aim;
        if (path.Count == 1)
        {
            // The robot stands on the frontier cell itself; head into the unknown neighbour.
            var neighbor = UnknownNeighbor(path[0]);
            if (neighbor < 0)
            {
                Status = "Explorando: aguardando nova varredura";
                return null;
            }

            aim = CellCenter(neighbor);
        }
        else
        {
            var targetIndex = 1;
            for (var index = Math.Min(path.Count - 1, LookaheadCells); index >= 2; index--)
            {
                var center = CellCenter(path[index]);
                if (HasLineOfSight(input.Pose, center, start))
                {
                    targetIndex = index;
                    break;
                }
            }

            aim = CellCenter(path[targetIndex]);
        }

        var desired = Math.Atan2(aim.Y - input.Pose.Y, aim.X - input.Pose.X);
        var error = WrapAngle(desired - input.Pose.Theta);
        RobotCommand command;
        if (Math.Abs(error) > TurnTolerance)
        {
            // The map frame is mirrored: turning left physically decreases the map heading.
            command = error > 0 ? RobotCommand.TurnRight : RobotCommand.TurnLeft;
        }
        else
        {
            var front = MinRange(input.Pose, input.Scan, input.Pose.Theta, FrontHalfAngle);
            if (front >= FrontClearance)
            {
                command = RobotCommand.Forward;
            }
            else
            {
                var left = MinRange(input.Pose, input.Scan, input.Pose.Theta - Math.PI / 2, SideHalfAngle);
                var right = MinRange(input.Pose, input.Scan, input.Pose.Theta + Math.PI / 2, SideHalfAngle);
                var rear = MinRange(input.Pose, input.Scan, input.Pose.Theta + Math.PI, FrontHalfAngle);
                command = left < TrappedClearance && right < TrappedClearance && rear >= FrontClearance
                    ? RobotCommand.Back
                    : left >= right ? RobotCommand.TurnLeft : RobotCommand.TurnRight;
            }
        }

        return Issue(command, input.Pose);
    }

    private void SearchReachable(int start, ref int frontier, bool exploring)
    {
        _queue.Clear();
        Array.Clear(_visited);
        _visited[start] = true;
        _parent[start] = -1;
        _queue.Enqueue(start);
        while (_queue.Count > 0)
        {
            var cell = _queue.Dequeue();
            if (exploring && frontier < 0 && IsFrontier(cell))
            {
                frontier = cell;
                return;
            }

            var x = cell % CoarseWidth;
            var y = cell / CoarseWidth;
            if (x > 0)
            {
                Visit(cell, cell - 1);
            }

            if (x < CoarseWidth - 1)
            {
                Visit(cell, cell + 1);
            }

            if (y > 0)
            {
                Visit(cell, cell - CoarseWidth);
            }

            if (y < CoarseHeight - 1)
            {
                Visit(cell, cell + CoarseWidth);
            }
        }
    }

    private void Visit(int from, int cell)
    {
        if (_visited[cell] || !Passable(cell))
        {
            return;
        }

        _visited[cell] = true;
        _parent[cell] = from;
        _queue.Enqueue(cell);
    }

    private bool Passable(int cell) => _knownFree[cell] && !_blocked[cell];

    private bool IsUnknown(int cell) => !_knownFree[cell] && !_blocked[cell];

    private bool IsFrontier(int cell)
    {
        if (!Passable(cell))
        {
            return false;
        }

        var x = cell % CoarseWidth;
        var y = cell / CoarseWidth;
        return (x > 0 && IsUnknown(cell - 1)) ||
               (x < CoarseWidth - 1 && IsUnknown(cell + 1)) ||
               (y > 0 && IsUnknown(cell - CoarseWidth)) ||
               (y < CoarseHeight - 1 && IsUnknown(cell + CoarseWidth));
    }

    private int UnknownNeighbor(int cell)
    {
        var x = cell % CoarseWidth;
        var y = cell / CoarseWidth;
        if (x > 0 && IsUnknown(cell - 1))
        {
            return cell - 1;
        }

        if (x < CoarseWidth - 1 && IsUnknown(cell + 1))
        {
            return cell + 1;
        }

        if (y > 0 && IsUnknown(cell - CoarseWidth))
        {
            return cell - CoarseWidth;
        }

        return y < CoarseHeight - 1 && IsUnknown(cell + CoarseWidth) ? cell + CoarseWidth : -1;
    }

    private List<int> BuildPath(int start, int target)
    {
        var path = _path;
        path.Clear();
        for (var cell = target; cell >= 0; cell = _parent[cell])
        {
            path.Add(cell);
            if (cell == start)
            {
                break;
            }
        }

        path.Reverse();
        return path;
    }

    private void BuildCoarseMap(NavigationInput input)
    {
        Array.Clear(_knownFree);
        Array.Clear(_blocked);
        foreach (var index in input.LaserCells)
        {
            var x = index % SlamSimulator.GridWidth / CellsPerCoarse;
            var y = index / SlamSimulator.GridWidth / CellsPerCoarse;
            _knownFree[y * CoarseWidth + x] = true;
        }

        var clearanceSquared = ObstacleClearance * ObstacleClearance;
        var radius = (int)Math.Ceiling(ObstacleClearance / CoarseResolution);
        foreach (var point in input.MapPoints)
        {
            var centerX = (point.X - SlamSimulator.GridOriginX) / CoarseResolution;
            var centerY = (point.Y - SlamSimulator.GridOriginY) / CoarseResolution;
            var baseX = (int)Math.Floor(centerX);
            var baseY = (int)Math.Floor(centerY);
            var minX = Math.Max(0, baseX - radius);
            var maxX = Math.Min(CoarseWidth - 1, baseX + radius);
            var minY = Math.Max(0, baseY - radius);
            var maxY = Math.Min(CoarseHeight - 1, baseY + radius);
            for (var cy = minY; cy <= maxY; cy++)
            {
                for (var cx = minX; cx <= maxX; cx++)
                {
                    var dx = (cx + 0.5 - centerX) * CoarseResolution;
                    var dy = (cy + 0.5 - centerY) * CoarseResolution;
                    if (dx * dx + dy * dy <= clearanceSquared)
                    {
                        _blocked[cy * CoarseWidth + cx] = true;
                    }
                }
            }
        }
    }

    private bool HasLineOfSight(Pose2D pose, PointF target, int startCell)
    {
        var dx = target.X - pose.X;
        var dy = target.Y - pose.Y;
        var distance = Math.Sqrt(dx * dx + dy * dy);
        var steps = Math.Max(1, (int)Math.Ceiling(distance / (CoarseResolution / 2)));
        for (var step = 1; step <= steps; step++)
        {
            var progress = (double)step / steps;
            var x = pose.X + dx * progress;
            var y = pose.Y + dy * progress;
            var cx = (int)Math.Floor((x - SlamSimulator.GridOriginX) / CoarseResolution);
            var cy = (int)Math.Floor((y - SlamSimulator.GridOriginY) / CoarseResolution);
            if (cx < 0 || cx >= CoarseWidth || cy < 0 || cy >= CoarseHeight)
            {
                return false;
            }

            var cell = cy * CoarseWidth + cx;
            if (cell != startCell && !Passable(cell))
            {
                return false;
            }
        }

        return true;
    }

    private static double MinRange(Pose2D pose, IReadOnlyList<PointF> scan, double centerAngle, double halfAngle)
    {
        var c = Math.Cos(pose.Theta);
        var s = Math.Sin(pose.Theta);
        var minimum = double.PositiveInfinity;
        foreach (var point in scan)
        {
            var dx = c * point.X - s * point.Y;
            var dy = s * point.X + c * point.Y;
            var range = Math.Sqrt(dx * dx + dy * dy);
            if (range < 1e-6 || range >= minimum)
            {
                continue;
            }

            if (Math.Abs(WrapAngle(Math.Atan2(dy, dx) - centerAngle)) <= halfAngle)
            {
                minimum = range;
            }
        }

        return minimum;
    }

    private static bool CommandCompleted(RobotCommand command, Pose2D before, Pose2D after)
    {
        var moved = Math.Sqrt(Math.Pow(after.X - before.X, 2) + Math.Pow(after.Y - before.Y, 2));
        return command is RobotCommand.Forward or RobotCommand.Back
            ? moved >= MotionTolerance
            : Math.Abs(WrapAngle(after.Theta - before.Theta)) >= TurnProgressTolerance;
    }

    private static RobotCommand RecoveryCommand(int attempt) => attempt switch
    {
        1 => RobotCommand.Back,
        2 => RobotCommand.TurnLeft,
        _ => RobotCommand.TurnRight
    };

    private RobotCommand Issue(RobotCommand command, Pose2D pose)
    {
        _pendingCommand = command;
        _pendingPose = pose;
        _pendingScans = 0;
        if (Phase == NavigationPhase.Exploring)
        {
            _exploreCommands++;
        }

        Status = $"{PhaseName()}: {RobotCommandProtocol.ToWire(command)}";
        return command;
    }

    private void Complete()
    {
        Phase = NavigationPhase.Completed;
        _pendingCommand = null;
        Status = "Mapeamento concluído: robô de volta ao ponto de origem";
    }

    private void Abort(string reason)
    {
        Phase = NavigationPhase.Aborted;
        _pendingCommand = null;
        Status = $"Navegação interrompida: {reason}";
    }

    private string PhaseName() => Phase switch
    {
        NavigationPhase.Exploring => "Explorando",
        NavigationPhase.Returning => "Retornando à origem",
        NavigationPhase.Completed => "Mapeamento concluído",
        NavigationPhase.Aborted => "Navegação interrompida",
        _ => "Navegação autônoma"
    };

    private static PointF CellCenter(int cell) =>
        new(
            (float)(SlamSimulator.GridOriginX + (cell % CoarseWidth + 0.5) * CoarseResolution),
            (float)(SlamSimulator.GridOriginY + (cell / CoarseWidth + 0.5) * CoarseResolution));

    private static double CellDistanceToOrigin(int cell)
    {
        var center = CellCenter(cell);
        return Math.Sqrt(center.X * center.X + center.Y * center.Y);
    }

    private static double OriginDistance(Pose2D pose) => Math.Sqrt(pose.X * pose.X + pose.Y * pose.Y);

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
}

using System.Drawing;

namespace LidarSlamDemo;

internal sealed record CoveragePlan(IReadOnlyList<PointF> Path)
{
    public static CoveragePlan Empty { get; } = new(Array.Empty<PointF>());
}

// Plans a lawnmower-style coverage route over the mapped free space, finishes one room before the next, and returns to the origin.
internal static class CoveragePathPlanner
{
    public const double SweepSpacing = 0.5;
    internal const double PlanningResolution = 0.1;
    internal const double ObstacleClearance = 0.32;
    private const int FineCellsPerPlanningCell = 4;
    private const double CoverageRadius = SweepSpacing / 2 + PlanningResolution;
    private const int MaxCoverageDetours = 500;
    private const double DoorMinGap = 0.3;
    private const double DoorMaxGap = 1.8;
    private const double DoorCollinearDot = 0.85;
    private const double DoorExtension = 0.2;
    private const double DoorBarrierRadius = PlanningResolution * 0.75;
    private static readonly int RowStep = (int)Math.Round(SweepSpacing / PlanningResolution);
    private static readonly int Width =
        (int)Math.Ceiling(SlamSimulator.GridWidth * SlamSimulator.GridResolution / PlanningResolution);
    private static readonly int Height =
        (int)Math.Ceiling(SlamSimulator.GridHeight * SlamSimulator.GridResolution / PlanningResolution);

    public static CoveragePlan Plan(
        IReadOnlyList<PointF> wallPoints,
        IReadOnlyList<PointF> temporaryPoints,
        IReadOnlyList<int> laserCells,
        Pose2D origin)
    {
        var planner = new Planner();
        return new CoveragePlan(planner.Build(wallPoints, temporaryPoints, laserCells, origin));
    }

    private sealed class Planner
    {
        private static readonly int[] NeighborX = [1, -1, 0, 0, 1, 1, -1, -1];
        private static readonly int[] NeighborY = [0, 0, 1, -1, 1, -1, 1, -1];
        private readonly bool[] _passable = new bool[Width * Height];
        private readonly bool[] _reachable = new bool[Width * Height];
        private readonly bool[] _covered = new bool[Width * Height];
        private readonly int[] _room = new int[Width * Height];
        private readonly bool[] _closed = new bool[Width * Height];
        private readonly int[] _parent = new int[Width * Height];
        private readonly int[] _cost = new int[Width * Height];
        private readonly List<int> _pathCells = [];
        private readonly List<PointF> _waypoints = [];

        public List<PointF> Build(
            IReadOnlyList<PointF> wallPoints,
            IReadOnlyList<PointF> temporaryPoints,
            IReadOnlyList<int> laserCells,
            Pose2D origin)
        {
            Array.Clear(_passable);
            foreach (var index in laserCells)
            {
                var x = index % SlamSimulator.GridWidth / FineCellsPerPlanningCell;
                var y = index / SlamSimulator.GridWidth / FineCellsPerPlanningCell;
                _passable[y * Width + x] = true;
            }

            foreach (var point in temporaryPoints)
            {
                var fineX = (int)Math.Round((point.X - SlamSimulator.GridOriginX) / SlamSimulator.GridResolution);
                var fineY = (int)Math.Round((point.Y - SlamSimulator.GridOriginY) / SlamSimulator.GridResolution);
                if (fineX < 0 || fineX >= SlamSimulator.GridWidth ||
                    fineY < 0 || fineY >= SlamSimulator.GridHeight)
                {
                    continue;
                }

                var x = fineX / FineCellsPerPlanningCell;
                var y = fineY / FineCellsPerPlanningCell;
                _passable[y * Width + x] = true;
            }

            var clearanceSquared = ObstacleClearance * ObstacleClearance;
            var radius = (int)Math.Ceiling(ObstacleClearance / PlanningResolution);
            foreach (var point in wallPoints)
            {
                var centerX = (point.X - SlamSimulator.GridOriginX) / PlanningResolution;
                var centerY = (point.Y - SlamSimulator.GridOriginY) / PlanningResolution;
                var baseX = (int)Math.Floor(centerX);
                var baseY = (int)Math.Floor(centerY);
                var minX = Math.Max(0, baseX - radius);
                var maxX = Math.Min(Width - 1, baseX + radius);
                var minY = Math.Max(0, baseY - radius);
                var maxY = Math.Min(Height - 1, baseY + radius);
                for (var cy = minY; cy <= maxY; cy++)
                {
                    for (var cx = minX; cx <= maxX; cx++)
                    {
                        var dx = (cx + 0.5 - centerX) * PlanningResolution;
                        var dy = (cy + 0.5 - centerY) * PlanningResolution;
                        if (dx * dx + dy * dy <= clearanceSquared)
                        {
                            _passable[cy * Width + cx] = false;
                        }
                    }
                }
            }

            var originPoint = new PointF((float)origin.X, (float)origin.Y);
            var originCell = FindNearestPassableCell(originPoint);
            if (originCell < 0)
            {
                return [];
            }

            MarkReachable(originCell);
            var roomCount = BuildRooms(wallPoints);
            var segments = BuildSegments();
            if (roomCount == 0 || segments.Count == 0)
            {
                return [];
            }

            Array.Clear(_covered);
            var path = new List<PointF> { originPoint };
            var used = new bool[segments.Count];
            var visitedRooms = new bool[roomCount];
            var currentPoint = originPoint;
            var currentCell = originCell;
            var coveredEdge = 0;
            var detours = 0;
            var remainingRooms = roomCount;
            var currentRoom = _room[originCell];

            while (remainingRooms > 0)
            {
                visitedRooms[currentRoom] = true;
                remainingRooms--;

                while (true)
                {
                    var best = -1;
                    var entryIsStart = true;
                    var bestDistance = double.MaxValue;
                    for (var index = 0; index < segments.Count; index++)
                    {
                        if (used[index] || segments[index].Room != currentRoom)
                        {
                            continue;
                        }

                        var segment = segments[index];
                        var startDistance = DistanceSquared(currentPoint, segment.Start);
                        if (startDistance < bestDistance)
                        {
                            bestDistance = startDistance;
                            best = index;
                            entryIsStart = true;
                        }

                        var endDistance = DistanceSquared(currentPoint, segment.End);
                        if (endDistance < bestDistance)
                        {
                            bestDistance = endDistance;
                            best = index;
                            entryIsStart = false;
                        }
                    }

                    if (best < 0)
                    {
                        break;
                    }

                    used[best] = true;
                    var chosen = segments[best];
                    var entry = entryIsStart ? chosen.Start : chosen.End;
                    var exit = entryIsStart ? chosen.End : chosen.Start;
                    var entryCell = CellOf(entry);
                    var roomRestriction = _room[currentCell] == currentRoom ? currentRoom : -1;
                    var cells = FindPath(currentCell, entryCell, roomRestriction);
                    if (cells.Count == 0)
                    {
                        continue;
                    }

                    AppendCells(path, cells, roomRestriction);
                    AddPoint(path, exit);
                    currentPoint = exit;
                    currentCell = CellOf(exit);
                }

                MarkCoverageFrom(path, coveredEdge);
                coveredEdge = path.Count - 1;

                while (detours < MaxCoverageDetours)
                {
                    var targetCell = FindNearestUncoveredCell(currentPoint, currentRoom);
                    if (targetCell < 0)
                    {
                        break;
                    }

                    var roomRestriction = _room[currentCell] == currentRoom ? currentRoom : -1;
                    var detourCells = FindPath(currentCell, targetCell, roomRestriction);
                    if (detourCells.Count == 0)
                    {
                        _covered[targetCell] = true;
                        continue;
                    }

                    var before = path.Count;
                    AppendCells(path, detourCells, roomRestriction);
                    if (path.Count == before)
                    {
                        _covered[targetCell] = true;
                        continue;
                    }

                    detours++;
                    MarkCoverageFrom(path, coveredEdge);
                    coveredEdge = path.Count - 1;
                    currentPoint = path[^1];
                    currentCell = CellOf(currentPoint);
                }

                if (remainingRooms == 0)
                {
                    break;
                }

                var nextCell = FindNearestUnvisitedRoomCell(currentCell, visitedRooms);
                if (nextCell < 0)
                {
                    break;
                }

                currentRoom = _room[nextCell];
            }

            var returnCells = FindPath(currentCell, originCell);
            if (returnCells.Count == 0)
            {
                return [];
            }

            AppendCells(path, returnCells);
            if (DistanceSquared(path[^1], originPoint) <= PlanningResolution * PlanningResolution)
            {
                path[^1] = originPoint;
            }
            else
            {
                AddPoint(path, originPoint);
            }

            if (path.Count < 2)
            {
                return [];
            }

            return path;
        }

        private List<Segment> BuildSegments()
        {
            var minX = Width;
            var minY = Height;
            var maxX = -1;
            var maxY = -1;
            for (var cell = 0; cell < _reachable.Length; cell++)
            {
                if (!_reachable[cell])
                {
                    continue;
                }

                var x = cell % Width;
                var y = cell / Width;
                if (x < minX)
                {
                    minX = x;
                }

                if (x > maxX)
                {
                    maxX = x;
                }

                if (y < minY)
                {
                    minY = y;
                }

                if (y > maxY)
                {
                    maxY = y;
                }
            }

            var segments = new List<Segment>();
            if (maxX < minX || maxY < minY)
            {
                return segments;
            }

            if (maxX - minX >= maxY - minY)
            {
                foreach (var row in SweepPositions(minY, maxY))
                {
                    var runStart = -1;
                    var runRoom = -1;
                    for (var x = minX; x <= maxX + 1; x++)
                    {
                        var free = x <= maxX && _reachable[row * Width + x];
                        var cellRoom = free ? _room[row * Width + x] : -1;
                        if (free && runStart >= 0 && cellRoom == runRoom)
                        {
                            continue;
                        }

                        if (runStart >= 0)
                        {
                            segments.Add(new Segment(CellCenter(runStart, row), CellCenter(x - 1, row), runRoom));
                            runStart = -1;
                            runRoom = -1;
                        }

                        if (free)
                        {
                            runStart = x;
                            runRoom = cellRoom;
                        }
                    }
                }
            }
            else
            {
                foreach (var column in SweepPositions(minX, maxX))
                {
                    var runStart = -1;
                    var runRoom = -1;
                    for (var y = minY; y <= maxY + 1; y++)
                    {
                        var free = y <= maxY && _reachable[y * Width + column];
                        var cellRoom = free ? _room[y * Width + column] : -1;
                        if (free && runStart >= 0 && cellRoom == runRoom)
                        {
                            continue;
                        }

                        if (runStart >= 0)
                        {
                            segments.Add(new Segment(CellCenter(column, runStart), CellCenter(column, y - 1), runRoom));
                            runStart = -1;
                            runRoom = -1;
                        }

                        if (free)
                        {
                            runStart = y;
                            runRoom = cellRoom;
                        }
                    }
                }
            }

            return segments;
        }

        private static IEnumerable<int> SweepPositions(int min, int max)
        {
            var span = max - min;
            if (span <= 0)
            {
                yield return min;
                yield break;
            }

            var intervals = Math.Max(1, (int)Math.Ceiling(span / (double)RowStep));
            for (var index = 0; index <= intervals; index++)
            {
                yield return min + (int)Math.Round(index * (double)span / intervals);
            }
        }

        private int BuildRooms(IReadOnlyList<PointF> wallPoints)
        {
            Array.Fill(_room, -1);
            var barrier = new bool[Width * Height];
            AddDoorBarriers(WallLineBuilder.Build(wallPoints), barrier);

            var roomCount = 0;
            var queue = new Queue<int>();
            for (var cell = 0; cell < _reachable.Length; cell++)
            {
                if (!_reachable[cell] || barrier[cell] || _room[cell] >= 0)
                {
                    continue;
                }

                var room = roomCount++;
                _room[cell] = room;
                queue.Enqueue(cell);
                while (queue.Count > 0)
                {
                    var current = queue.Dequeue();
                    var x = current % Width;
                    var y = current / Width;
                    if (x > 0)
                    {
                        VisitRoom(current - 1, room, barrier, queue);
                    }

                    if (x < Width - 1)
                    {
                        VisitRoom(current + 1, room, barrier, queue);
                    }

                    if (y > 0)
                    {
                        VisitRoom(current - Width, room, barrier, queue);
                    }

                    if (y < Height - 1)
                    {
                        VisitRoom(current + Width, room, barrier, queue);
                    }
                }
            }

            if (roomCount > 0)
            {
                queue.Clear();
                for (var cell = 0; cell < _reachable.Length; cell++)
                {
                    if (_reachable[cell] && _room[cell] >= 0)
                    {
                        queue.Enqueue(cell);
                    }
                }

                // Doorway barrier cells join the nearest neighbouring room so every reachable cell has a room.
                while (queue.Count > 0)
                {
                    var current = queue.Dequeue();
                    var x = current % Width;
                    var y = current / Width;
                    if (x > 0)
                    {
                        VisitRoom(current - 1, _room[current], null, queue);
                    }

                    if (x < Width - 1)
                    {
                        VisitRoom(current + 1, _room[current], null, queue);
                    }

                    if (y > 0)
                    {
                        VisitRoom(current - Width, _room[current], null, queue);
                    }

                    if (y < Height - 1)
                    {
                        VisitRoom(current + Width, _room[current], null, queue);
                    }
                }
            }

            return roomCount;
        }

        private void VisitRoom(int cell, int room, bool[]? barrier, Queue<int> queue)
        {
            if (!_reachable[cell] || _room[cell] >= 0 || (barrier is not null && barrier[cell]))
            {
                return;
            }

            _room[cell] = room;
            queue.Enqueue(cell);
        }

        private void AddDoorBarriers(IReadOnlyList<PointF[]> lines, bool[] barrier)
        {
            var endpoints = new List<WallEndpoint>();
            for (var index = 0; index < lines.Count; index++)
            {
                var line = lines[index];
                if (line.Length < 2)
                {
                    continue;
                }

                var first = line[0];
                if (TryNormalize(first.X - line[1].X, first.Y - line[1].Y, out var firstX, out var firstY))
                {
                    endpoints.Add(new WallEndpoint(first, firstX, firstY, index));
                }

                var last = line[^1];
                if (TryNormalize(last.X - line[^2].X, last.Y - line[^2].Y, out var lastX, out var lastY))
                {
                    endpoints.Add(new WallEndpoint(last, lastX, lastY, index));
                }
            }

            var minGapSquared = DoorMinGap * DoorMinGap;
            var maxGapSquared = DoorMaxGap * DoorMaxGap;
            for (var firstIndex = 0; firstIndex < endpoints.Count; firstIndex++)
            {
                for (var secondIndex = firstIndex + 1; secondIndex < endpoints.Count; secondIndex++)
                {
                    var first = endpoints[firstIndex];
                    var second = endpoints[secondIndex];
                    if (first.Line == second.Line)
                    {
                        continue;
                    }

                    var gapX = second.Point.X - first.Point.X;
                    var gapY = second.Point.Y - first.Point.Y;
                    var gapSquared = gapX * gapX + gapY * gapY;
                    if (gapSquared < minGapSquared || gapSquared > maxGapSquared)
                    {
                        continue;
                    }

                    var gap = Math.Sqrt(gapSquared);
                    var directionX = gapX / gap;
                    var directionY = gapY / gap;
                    var fromFirst = directionX * first.OutX + directionY * first.OutY;
                    var fromSecond = -directionX * second.OutX - directionY * second.OutY;
                    if (fromFirst < DoorCollinearDot || fromSecond < DoorCollinearDot)
                    {
                        continue;
                    }

                    MarkBarrier(
                        new PointF(
                            (float)(first.Point.X - directionX * DoorExtension),
                            (float)(first.Point.Y - directionY * DoorExtension)),
                        new PointF(
                            (float)(second.Point.X + directionX * DoorExtension),
                            (float)(second.Point.Y + directionY * DoorExtension)),
                        barrier);
                }
            }
        }

        private void MarkBarrier(PointF start, PointF end, bool[] barrier)
        {
            var radiusSquared = DoorBarrierRadius * DoorBarrierRadius;
            var minX = Math.Max(0, (int)Math.Floor(
                (Math.Min(start.X, end.X) - DoorBarrierRadius - SlamSimulator.GridOriginX) / PlanningResolution));
            var maxX = Math.Min(Width - 1, (int)Math.Floor(
                (Math.Max(start.X, end.X) + DoorBarrierRadius - SlamSimulator.GridOriginX) / PlanningResolution));
            var minY = Math.Max(0, (int)Math.Floor(
                (Math.Min(start.Y, end.Y) - DoorBarrierRadius - SlamSimulator.GridOriginY) / PlanningResolution));
            var maxY = Math.Min(Height - 1, (int)Math.Floor(
                (Math.Max(start.Y, end.Y) + DoorBarrierRadius - SlamSimulator.GridOriginY) / PlanningResolution));
            for (var cy = minY; cy <= maxY; cy++)
            {
                for (var cx = minX; cx <= maxX; cx++)
                {
                    if (DistanceToSegmentSquared(CellCenter(cx, cy), start, end) <= radiusSquared)
                    {
                        barrier[cy * Width + cx] = true;
                    }
                }
            }
        }

        private static bool TryNormalize(double x, double y, out double normalizedX, out double normalizedY)
        {
            var length = Math.Sqrt(x * x + y * y);
            if (length <= 1e-9)
            {
                normalizedX = 0;
                normalizedY = 0;
                return false;
            }

            normalizedX = x / length;
            normalizedY = y / length;
            return true;
        }

        private void MarkReachable(int originCell)
        {
            Array.Clear(_reachable);
            var queue = new Queue<int>();
            _reachable[originCell] = true;
            queue.Enqueue(originCell);
            while (queue.Count > 0)
            {
                var cell = queue.Dequeue();
                var x = cell % Width;
                var y = cell / Width;
                if (x > 0)
                {
                    VisitReachable(cell - 1, queue);
                }

                if (x < Width - 1)
                {
                    VisitReachable(cell + 1, queue);
                }

                if (y > 0)
                {
                    VisitReachable(cell - Width, queue);
                }

                if (y < Height - 1)
                {
                    VisitReachable(cell + Width, queue);
                }
            }
        }

        private void VisitReachable(int cell, Queue<int> queue)
        {
            if (_reachable[cell] || !_passable[cell])
            {
                return;
            }

            _reachable[cell] = true;
            queue.Enqueue(cell);
        }

        private int FindNearestPassableCell(PointF point)
        {
            var x = (int)Math.Floor((point.X - SlamSimulator.GridOriginX) / PlanningResolution);
            var y = (int)Math.Floor((point.Y - SlamSimulator.GridOriginY) / PlanningResolution);
            if (x >= 0 && x < Width && y >= 0 && y < Height && _passable[y * Width + x])
            {
                return y * Width + x;
            }

            var bestCell = -1;
            var bestDistance = double.MaxValue;
            var radius = 20;
            for (var cy = Math.Max(0, y - radius); cy <= Math.Min(Height - 1, y + radius); cy++)
            {
                for (var cx = Math.Max(0, x - radius); cx <= Math.Min(Width - 1, x + radius); cx++)
                {
                    var cell = cy * Width + cx;
                    if (!_passable[cell])
                    {
                        continue;
                    }

                    var center = CellCenter(cx, cy);
                    var distance = DistanceSquared(point, center);
                    if (distance < bestDistance)
                    {
                        bestDistance = distance;
                        bestCell = cell;
                    }
                }
            }

            return bestCell;
        }

        private List<int> FindPath(int start, int goal, int room = -1)
        {
            _pathCells.Clear();
            if (start < 0 || goal < 0 || !CanUse(start, room) || !CanUse(goal, room))
            {
                return _pathCells;
            }

            if (start == goal)
            {
                _pathCells.Add(start);
                return _pathCells;
            }

            Array.Fill(_cost, int.MaxValue);
            Array.Clear(_closed);
            Array.Fill(_parent, -1);
            var open = new PriorityQueue<int, int>();
            _cost[start] = 0;
            open.Enqueue(start, Heuristic(start, goal));
            var found = false;
            while (open.TryDequeue(out var cell, out _))
            {
                if (_closed[cell])
                {
                    continue;
                }

                _closed[cell] = true;
                if (cell == goal)
                {
                    found = true;
                    break;
                }

                var x = cell % Width;
                var y = cell / Width;
                for (var direction = 0; direction < 8; direction++)
                {
                    var nextX = x + NeighborX[direction];
                    var nextY = y + NeighborY[direction];
                    if (nextX < 0 || nextX >= Width || nextY < 0 || nextY >= Height)
                    {
                        continue;
                    }

                    var next = nextY * Width + nextX;
                    if (!CanUse(next, room) || _closed[next])
                    {
                        continue;
                    }

                    if (direction >= 4 &&
                        (!CanUse(y * Width + nextX, room) || !CanUse(nextY * Width + x, room)))
                    {
                        continue;
                    }

                    var stepCost = direction >= 4 ? 14 : 10;
                    var cost = _cost[cell] + stepCost;
                    if (cost >= _cost[next])
                    {
                        continue;
                    }

                    _cost[next] = cost;
                    _parent[next] = cell;
                    open.Enqueue(next, cost + Heuristic(next, goal));
                }
            }

            if (!found)
            {
                return _pathCells;
            }

            for (var cell = goal; cell >= 0; cell = _parent[cell])
            {
                _pathCells.Add(cell);
                if (cell == start)
                {
                    break;
                }
            }

            _pathCells.Reverse();
            return _pathCells;
        }

        private int FindNearestUnvisitedRoomCell(int startCell, bool[] visitedRooms)
        {
            if (!_passable[startCell])
            {
                return -1;
            }

            Array.Fill(_cost, int.MaxValue);
            Array.Clear(_closed);
            var open = new PriorityQueue<int, int>();
            _cost[startCell] = 0;
            open.Enqueue(startCell, 0);
            while (open.TryDequeue(out var cell, out _))
            {
                if (_closed[cell])
                {
                    continue;
                }

                _closed[cell] = true;
                if (cell != startCell)
                {
                    var room = _room[cell];
                    if (room >= 0 && !visitedRooms[room])
                    {
                        return cell;
                    }
                }

                var x = cell % Width;
                var y = cell / Width;
                for (var direction = 0; direction < 8; direction++)
                {
                    var nextX = x + NeighborX[direction];
                    var nextY = y + NeighborY[direction];
                    if (nextX < 0 || nextX >= Width || nextY < 0 || nextY >= Height)
                    {
                        continue;
                    }

                    var next = nextY * Width + nextX;
                    if (!_passable[next] || _closed[next])
                    {
                        continue;
                    }

                    if (direction >= 4 &&
                        (!_passable[y * Width + nextX] || !_passable[nextY * Width + x]))
                    {
                        continue;
                    }

                    var stepCost = direction >= 4 ? 14 : 10;
                    var cost = _cost[cell] + stepCost;
                    if (cost >= _cost[next])
                    {
                        continue;
                    }

                    _cost[next] = cost;
                    open.Enqueue(next, cost);
                }
            }

            return -1;
        }

        private bool CanUse(int cell, int room) =>
            _passable[cell] && (room < 0 || _room[cell] == room);

        private void AppendCells(List<PointF> path, List<int> cells, int room = -1)
        {
            _waypoints.Clear();
            foreach (var cell in cells)
            {
                _waypoints.Add(CellCenter(cell % Width, cell / Width));
            }

            var index = 0;
            while (index < _waypoints.Count)
            {
                var farthest = index;
                for (var candidate = _waypoints.Count - 1; candidate >= index; candidate--)
                {
                    if (HasLineOfSight(path[^1], _waypoints[candidate], room))
                    {
                        farthest = candidate;
                        break;
                    }
                }

                AddPoint(path, _waypoints[farthest]);
                index = farthest + 1;
            }
        }

        private bool HasLineOfSight(PointF from, PointF to, int room = -1)
        {
            var dx = to.X - from.X;
            var dy = to.Y - from.Y;
            var distance = Math.Sqrt(dx * dx + dy * dy);
            var steps = Math.Max(1, (int)Math.Ceiling(distance / (PlanningResolution / 4)));
            for (var step = 0; step <= steps; step++)
            {
                var progress = (double)step / steps;
                var x = from.X + dx * progress;
                var y = from.Y + dy * progress;
                var cx = (int)Math.Floor((x - SlamSimulator.GridOriginX) / PlanningResolution);
                var cy = (int)Math.Floor((y - SlamSimulator.GridOriginY) / PlanningResolution);
                if (cx < 0 || cx >= Width || cy < 0 || cy >= Height || !CanUse(cy * Width + cx, room))
                {
                    return false;
                }
            }

            return true;
        }

        private void MarkSegmentCoverage(PointF start, PointF end)
        {
            var minX = Math.Max(0, (int)Math.Floor(
                (Math.Min(start.X, end.X) - CoverageRadius - SlamSimulator.GridOriginX) / PlanningResolution));
            var maxX = Math.Min(Width - 1, (int)Math.Floor(
                (Math.Max(start.X, end.X) + CoverageRadius - SlamSimulator.GridOriginX) / PlanningResolution));
            var minY = Math.Max(0, (int)Math.Floor(
                (Math.Min(start.Y, end.Y) - CoverageRadius - SlamSimulator.GridOriginY) / PlanningResolution));
            var maxY = Math.Min(Height - 1, (int)Math.Floor(
                (Math.Max(start.Y, end.Y) + CoverageRadius - SlamSimulator.GridOriginY) / PlanningResolution));
            var radiusSquared = CoverageRadius * CoverageRadius;
            for (var cy = minY; cy <= maxY; cy++)
            {
                for (var cx = minX; cx <= maxX; cx++)
                {
                    var cell = cy * Width + cx;
                    if (_covered[cell] || !_reachable[cell])
                    {
                        continue;
                    }

                    var center = CellCenter(cx, cy);
                    if (DistanceToSegmentSquared(center, start, end) <= radiusSquared)
                    {
                        _covered[cell] = true;
                    }
                }
            }
        }

        private int FindNearestUncoveredCell(PointF point, int room = -1)
        {
            var bestCell = -1;
            var bestDistance = double.MaxValue;
            for (var cell = 0; cell < _reachable.Length; cell++)
            {
                if (!_reachable[cell] || _covered[cell] || (room >= 0 && _room[cell] != room))
                {
                    continue;
                }

                var center = CellCenter(cell % Width, cell / Width);
                var distance = DistanceSquared(point, center);
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    bestCell = cell;
                }
            }

            return bestCell;
        }

        private void MarkCoverageFrom(List<PointF> path, int edgeIndex)
        {
            for (var index = edgeIndex; index + 1 < path.Count; index++)
            {
                MarkSegmentCoverage(path[index], path[index + 1]);
            }
        }

        private static double DistanceToSegmentSquared(PointF point, PointF start, PointF end)
        {
            var dx = end.X - start.X;
            var dy = end.Y - start.Y;
            var lengthSquared = dx * dx + dy * dy;
            if (lengthSquared <= 1e-9)
            {
                return DistanceSquared(point, start);
            }

            var progress = Math.Clamp(
                ((point.X - start.X) * dx + (point.Y - start.Y) * dy) / lengthSquared, 0, 1);
            var closest = new PointF((float)(start.X + progress * dx), (float)(start.Y + progress * dy));
            return DistanceSquared(point, closest);
        }

        private static int Heuristic(int cell, int goal)
        {
            var dx = Math.Abs(cell % Width - goal % Width);
            var dy = Math.Abs(cell / Width - goal / Width);
            return 10 * Math.Max(dx, dy) + 4 * Math.Min(dx, dy);
        }

        private static int CellOf(PointF point)
        {
            var x = Math.Clamp(
                (int)Math.Floor((point.X - SlamSimulator.GridOriginX) / PlanningResolution), 0, Width - 1);
            var y = Math.Clamp(
                (int)Math.Floor((point.Y - SlamSimulator.GridOriginY) / PlanningResolution), 0, Height - 1);
            return y * Width + x;
        }

        private static PointF CellCenter(int x, int y) =>
            new(
                (float)(SlamSimulator.GridOriginX + (x + 0.5) * PlanningResolution),
                (float)(SlamSimulator.GridOriginY + (y + 0.5) * PlanningResolution));

        private static void AddPoint(List<PointF> path, PointF point)
        {
            if (DistanceSquared(path[^1], point) <= 1e-8)
            {
                return;
            }

            path.Add(point);
        }

        private static double DistanceSquared(PointF first, PointF second)
        {
            var dx = first.X - second.X;
            var dy = first.Y - second.Y;
            return dx * dx + dy * dy;
        }
    }

    private readonly record struct Segment(PointF Start, PointF End, int Room);

    private readonly record struct WallEndpoint(PointF Point, double OutX, double OutY, int Line);
}

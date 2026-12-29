using System.Drawing;

namespace LidarSlamDemo;

internal sealed record CoveragePlan(IReadOnlyList<PointF> Path)
{
    public static CoveragePlan Empty { get; } = new(Array.Empty<PointF>());
}

// Plans a lawnmower-style coverage route over the mapped free space and returns to the origin.
internal static class CoveragePathPlanner
{
    public const double SweepSpacing = 0.5;
    internal const double PlanningResolution = 0.1;
    internal const double ObstacleClearance = 0.32;
    private const int FineCellsPerPlanningCell = 4;
    private const double CoverageRadius = SweepSpacing / 2 + PlanningResolution;
    private const int MaxCoverageDetours = 500;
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
            var segments = BuildSegments();
            if (segments.Count == 0)
            {
                return [];
            }

            var path = new List<PointF> { originPoint };
            var used = new bool[segments.Count];
            var currentPoint = originPoint;
            var currentCell = originCell;
            for (var visited = 0; visited < segments.Count; visited++)
            {
                var best = -1;
                var entryIsStart = true;
                var bestDistance = double.MaxValue;
                for (var index = 0; index < segments.Count; index++)
                {
                    if (used[index])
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
                var cells = FindPath(currentCell, entryCell);
                if (cells.Count == 0)
                {
                    continue;
                }

                AppendCells(path, cells);
                AddPoint(path, exit);
                currentPoint = exit;
                currentCell = CellOf(exit);
            }

            Array.Clear(_covered);
            for (var index = 0; index + 1 < path.Count; index++)
            {
                MarkSegmentCoverage(path[index], path[index + 1]);
            }

            for (var detour = 0; detour < MaxCoverageDetours; detour++)
            {
                var targetCell = FindNearestUncoveredCell(currentPoint);
                if (targetCell < 0)
                {
                    break;
                }

                var detourCells = FindPath(currentCell, targetCell);
                if (detourCells.Count == 0)
                {
                    break;
                }

                var before = path.Count;
                AppendCells(path, detourCells);
                if (path.Count == before)
                {
                    _covered[targetCell] = true;
                    continue;
                }

                for (var index = Math.Max(0, before - 1); index + 1 < path.Count; index++)
                {
                    MarkSegmentCoverage(path[index], path[index + 1]);
                }

                currentPoint = path[^1];
                currentCell = CellOf(currentPoint);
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
                    for (var x = minX; x <= maxX + 1; x++)
                    {
                        var free = x <= maxX && _reachable[row * Width + x];
                        if (free)
                        {
                            if (runStart < 0)
                            {
                                runStart = x;
                            }
                        }
                        else if (runStart >= 0)
                        {
                            segments.Add(new Segment(CellCenter(runStart, row), CellCenter(x - 1, row)));
                            runStart = -1;
                        }
                    }
                }
            }
            else
            {
                foreach (var column in SweepPositions(minX, maxX))
                {
                    var runStart = -1;
                    for (var y = minY; y <= maxY + 1; y++)
                    {
                        var free = y <= maxY && _reachable[y * Width + column];
                        if (free)
                        {
                            if (runStart < 0)
                            {
                                runStart = y;
                            }
                        }
                        else if (runStart >= 0)
                        {
                            segments.Add(new Segment(CellCenter(column, runStart), CellCenter(column, y - 1)));
                            runStart = -1;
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

        private List<int> FindPath(int start, int goal)
        {
            _pathCells.Clear();
            if (start < 0 || goal < 0 || !_passable[start] || !_passable[goal])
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

        private void AppendCells(List<PointF> path, List<int> cells)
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
                    if (HasLineOfSight(path[^1], _waypoints[candidate]))
                    {
                        farthest = candidate;
                        break;
                    }
                }

                AddPoint(path, _waypoints[farthest]);
                index = farthest + 1;
            }
        }

        private bool HasLineOfSight(PointF from, PointF to)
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
                if (cx < 0 || cx >= Width || cy < 0 || cy >= Height || !_passable[cy * Width + cx])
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

        private int FindNearestUncoveredCell(PointF point)
        {
            var bestCell = -1;
            var bestDistance = double.MaxValue;
            for (var cell = 0; cell < _reachable.Length; cell++)
            {
                if (!_reachable[cell] || _covered[cell])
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

    private readonly record struct Segment(PointF Start, PointF End);
}

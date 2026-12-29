using System.Drawing;

namespace LidarSlamDemo;

internal static class WallLineBuilder
{
    private const double MaxWallGap = 0.15;
    private const double SimplifyTolerance = SlamSimulator.GridResolution * 2;
    private const int HoughAngleBins = 180;
    private const int HoughRhoBins = 401;
    private const double HoughRhoMin = -10;
    private const double HoughRhoResolution = 0.05;
    private const double HoughDetectBand = 0.085;
    private const double HoughConsumeBand = 0.12;
    private const double HoughMinLength = 0.4;
    private const int HoughMinSupport = 6;
    private const double CornerSnapDistance = 0.2;
    private static readonly double[] HoughCos = CreateHoughCos();
    private static readonly double[] HoughSin = CreateHoughSin();

    [ThreadStatic]
    private static HoughScratch? _houghScratch;

    private static double[] CreateHoughCos()
    {
        var values = new double[HoughAngleBins];
        for (var i = 0; i < values.Length; i++)
        {
            values[i] = Math.Cos(i * Math.PI / HoughAngleBins);
        }

        return values;
    }

    private static double[] CreateHoughSin()
    {
        var values = new double[HoughAngleBins];
        for (var i = 0; i < values.Length; i++)
        {
            values[i] = Math.Sin(i * Math.PI / HoughAngleBins);
        }

        return values;
    }

    public static IReadOnlyList<PointF[]> Build(IReadOnlyList<PointF> wallPoints)
    {
        if (wallPoints.Count == 0)
        {
            return Array.Empty<PointF[]>();
        }

        var cellIndices = new Dictionary<long, int>();
        var points = new List<PointF>();
        for (var i = 0; i < wallPoints.Count; i++)
        {
            var point = wallPoints[i];
            var x = (int)Math.Round((point.X - SlamSimulator.GridOriginX) / SlamSimulator.GridResolution);
            var y = (int)Math.Round((point.Y - SlamSimulator.GridOriginY) / SlamSimulator.GridResolution);
            var key = PackCell(x, y);
            if (cellIndices.ContainsKey(key))
            {
                continue;
            }

            cellIndices.Add(key, points.Count);
            points.Add(ToWorld(x, y));
        }

        var remaining = new bool[points.Count];
        Array.Fill(remaining, true);
        var lines = new List<PointF[]>();
        ExtractStraightLines(points, remaining, lines);
        var leftover = new List<PointF>();
        for (var i = 0; i < points.Count; i++)
        {
            if (remaining[i])
            {
                leftover.Add(points[i]);
            }
        }

        if (leftover.Count > 0)
        {
            lines.AddRange(BuildConnectedLines(leftover));
        }

        ExtendIntersections(lines);
        return lines;
    }

    private static void ExtractStraightLines(List<PointF> points, bool[] remaining, List<PointF[]> lines)
    {
        var scratch = _houghScratch ??= new HoughScratch();
        var accumulator = scratch.Accumulator;
        var projections = scratch.Projections;
        while (true)
        {
            Array.Clear(accumulator);
            for (var i = 0; i < points.Count; i++)
            {
                if (!remaining[i])
                {
                    continue;
                }

                var x = points[i].X;
                var y = points[i].Y;
                for (var angle = 0; angle < HoughAngleBins; angle++)
                {
                    var rho = x * HoughCos[angle] + y * HoughSin[angle];
                    var rhoIndex = (int)Math.Round((rho - HoughRhoMin) / HoughRhoResolution);
                    if ((uint)rhoIndex < HoughRhoBins)
                    {
                        accumulator[angle * HoughRhoBins + rhoIndex]++;
                    }
                }
            }

            var extracted = false;
            while (true)
            {
                var peak = -1;
                var peakCount = 0;
                for (var i = 0; i < accumulator.Length; i++)
                {
                    if (accumulator[i] > peakCount)
                    {
                        peakCount = accumulator[i];
                        peak = i;
                    }
                }

                if (peak < 0 || peakCount < HoughMinSupport)
                {
                    break;
                }

                accumulator[peak] = 0;
                var peakAngle = peak / HoughRhoBins;
                var peakRho = HoughRhoMin + (peak % HoughRhoBins) * HoughRhoResolution;
                var cos = HoughCos[peakAngle];
                var sin = HoughSin[peakAngle];
                projections.Clear();
                for (var i = 0; i < points.Count; i++)
                {
                    if (!remaining[i])
                    {
                        continue;
                    }

                    var x = points[i].X;
                    var y = points[i].Y;
                    if (Math.Abs(x * cos + y * sin - peakRho) > HoughDetectBand)
                    {
                        continue;
                    }

                    projections.Add((-x * sin + y * cos, i));
                }

                projections.Sort((first, second) => first.T.CompareTo(second.T));
                var bestStart = -1;
                var bestEnd = -1;
                var bestSpan = 0.0;
                for (var start = 0; start < projections.Count;)
                {
                    var end = start;
                    while (end + 1 < projections.Count &&
                        projections[end + 1].T - projections[end].T <= MaxWallGap)
                    {
                        end++;
                    }

                    var span = projections[end].T - projections[start].T;
                    if (end - start + 1 >= HoughMinSupport && span > bestSpan)
                    {
                        bestSpan = span;
                        bestStart = start;
                        bestEnd = end;
                    }

                    start = end + 1;
                }

                if (bestStart < 0 || bestSpan < HoughMinLength)
                {
                    continue;
                }

                var sumX = 0.0;
                var sumY = 0.0;
                var count = bestEnd - bestStart + 1;
                for (var i = bestStart; i <= bestEnd; i++)
                {
                    var point = points[projections[i].Index];
                    sumX += point.X;
                    sumY += point.Y;
                }

                var centerX = sumX / count;
                var centerY = sumY / count;
                var xx = 0.0;
                var xy = 0.0;
                var yy = 0.0;
                for (var i = bestStart; i <= bestEnd; i++)
                {
                    var point = points[projections[i].Index];
                    var dx = point.X - centerX;
                    var dy = point.Y - centerY;
                    xx += dx * dx;
                    xy += dx * dy;
                    yy += dy * dy;
                }

                var directionAngle = 0.5 * Math.Atan2(2 * xy, xx - yy);
                var dirX = Math.Cos(directionAngle);
                var dirY = Math.Sin(directionAngle);
                var normalX = -dirY;
                var normalY = dirX;
                var minT = double.PositiveInfinity;
                var maxT = double.NegativeInfinity;
                var residualSum = 0.0;
                for (var i = bestStart; i <= bestEnd; i++)
                {
                    var point = points[projections[i].Index];
                    var dx = point.X - centerX;
                    var dy = point.Y - centerY;
                    var t = dx * dirX + dy * dirY;
                    minT = Math.Min(minT, t);
                    maxT = Math.Max(maxT, t);
                    var residual = dx * normalX + dy * normalY;
                    residualSum += residual * residual;
                }

                if (maxT - minT < HoughMinLength ||
                    Math.Sqrt(residualSum / count) > HoughConsumeBand)
                {
                    continue;
                }

                for (var i = 0; i < points.Count; i++)
                {
                    if (!remaining[i])
                    {
                        continue;
                    }

                    var point = points[i];
                    var dx = point.X - centerX;
                    var dy = point.Y - centerY;
                    var perpendicular = dx * normalX + dy * normalY;
                    if (Math.Abs(perpendicular) > HoughConsumeBand)
                    {
                        continue;
                    }

                    var along = dx * dirX + dy * dirY;
                    if (along < minT - MaxWallGap || along > maxT + MaxWallGap)
                    {
                        continue;
                    }

                    remaining[i] = false;
                }

                lines.Add(
                [
                    new PointF((float)(centerX + dirX * minT), (float)(centerY + dirY * minT)),
                    new PointF((float)(centerX + dirX * maxT), (float)(centerY + dirY * maxT))
                ]);
                extracted = true;
                break;
            }

            if (!extracted)
            {
                break;
            }
        }
    }

    private static void ExtendIntersections(List<PointF[]> lines)
    {
        for (var i = 0; i < lines.Count; i++)
        {
            var first = lines[i];
            if (first.Length != 2)
            {
                continue;
            }

            for (var j = i + 1; j < lines.Count; j++)
            {
                var second = lines[j];
                if (second.Length != 2)
                {
                    continue;
                }

                var firstX = first[1].X - first[0].X;
                var firstY = first[1].Y - first[0].Y;
                var secondX = second[1].X - second[0].X;
                var secondY = second[1].Y - second[0].Y;
                var determinant = firstX * secondY - firstY * secondX;
                if (Math.Abs(determinant) < 1e-6)
                {
                    continue;
                }

                var offsetX = second[0].X - first[0].X;
                var offsetY = second[0].Y - first[0].Y;
                var firstT = (offsetX * secondY - offsetY * secondX) / determinant;
                var secondT = (offsetX * firstY - offsetY * firstX) / determinant;
                var firstLength = Math.Sqrt(firstX * firstX + firstY * firstY);
                var secondLength = Math.Sqrt(secondX * secondX + secondY * secondY);
                if (!IsNearEndpoint(firstT, firstLength) || !IsNearEndpoint(secondT, secondLength))
                {
                    continue;
                }

                var intersection = new PointF(
                    (float)(first[0].X + firstT * firstX),
                    (float)(first[0].Y + firstT * firstY));
                ExtendEndpoint(first, firstT * firstLength, intersection);
                ExtendEndpoint(second, secondT * secondLength, intersection);
            }
        }
    }

    private static bool IsNearEndpoint(double t, double length)
    {
        if (t < 0)
        {
            return -t * length <= CornerSnapDistance;
        }

        if (t > 1)
        {
            return (t - 1) * length <= CornerSnapDistance;
        }

        return true;
    }

    private static void ExtendEndpoint(PointF[] line, double distance, PointF point)
    {
        double length = (line[1].X - line[0].X) * (line[1].X - line[0].X) +
            (line[1].Y - line[0].Y) * (line[1].Y - line[0].Y);
        length = Math.Sqrt(length);
        if (distance < 0 && -distance <= CornerSnapDistance)
        {
            line[0] = point;
        }
        else if (distance > length && distance - length <= CornerSnapDistance)
        {
            line[1] = point;
        }
    }

    private static IReadOnlyList<PointF[]> BuildConnectedLines(IReadOnlyList<PointF> wallPoints)
    {
        var cellIndices = new Dictionary<long, int>();
        var cellX = new List<int>();
        var cellY = new List<int>();
        for (var i = 0; i < wallPoints.Count; i++)
        {
            var point = wallPoints[i];
            var x = (int)Math.Round((point.X - SlamSimulator.GridOriginX) / SlamSimulator.GridResolution);
            var y = (int)Math.Round((point.Y - SlamSimulator.GridOriginY) / SlamSimulator.GridResolution);
            var key = PackCell(x, y);
            if (cellIndices.ContainsKey(key))
            {
                continue;
            }

            cellIndices.Add(key, cellX.Count);
            cellX.Add(x);
            cellY.Add(y);
        }

        var nodeCount = cellX.Count;
        var edges = FindEdges(cellIndices, cellX, cellY);
        var adjacency = new List<int>[nodeCount];
        for (var i = 0; i < nodeCount; i++)
        {
            adjacency[i] = new List<int>(4);
        }

        for (var edge = 0; edge < edges.Count; edge++)
        {
            var (a, b) = edges[edge];
            adjacency[a].Add(edge);
            adjacency[b].Add(edge);
        }

        var used = new bool[edges.Count];
        var lines = new List<PointF[]>();
        for (var node = 0; node < nodeCount; node++)
        {
            if (adjacency[node].Count == 1 && !used[adjacency[node][0]])
            {
                TraceLine(node, adjacency[node][0], edges, adjacency, used, cellX, cellY, lines);
            }
        }

        for (var node = 0; node < nodeCount; node++)
        {
            while (true)
            {
                var edge = -1;
                foreach (var candidate in adjacency[node])
                {
                    if (!used[candidate])
                    {
                        edge = candidate;
                        break;
                    }
                }

                if (edge < 0)
                {
                    break;
                }

                TraceLine(node, edge, edges, adjacency, used, cellX, cellY, lines);
            }

            if (adjacency[node].Count == 0)
            {
                lines.Add([ToWorld(cellX[node], cellY[node])]);
            }
        }

        return lines;
    }

    private static List<(int A, int B)> FindEdges(
        Dictionary<long, int> cellIndices, List<int> cellX, List<int> cellY)
    {
        var nodeCount = cellX.Count;
        var maxCells = MaxWallGap / SlamSimulator.GridResolution;
        var maxDistanceSquared = maxCells * maxCells + 1e-9;
        var radius = (int)Math.Ceiling(maxCells);
        var nearest = new int[8];
        var nearestDistance = new double[8];
        var edgeKeys = new HashSet<long>();
        var edges = new List<(int A, int B)>();
        for (var i = 0; i < nodeCount; i++)
        {
            Array.Fill(nearest, -1);
            Array.Fill(nearestDistance, double.PositiveInfinity);
            var x = cellX[i];
            var y = cellY[i];
            for (var dy = -radius; dy <= radius; dy++)
            {
                for (var dx = -radius; dx <= radius; dx++)
                {
                    if (dx == 0 && dy == 0)
                    {
                        continue;
                    }

                    var distanceSquared = dx * dx + dy * dy;
                    if (distanceSquared > maxDistanceSquared)
                    {
                        continue;
                    }

                    if (!cellIndices.TryGetValue(PackCell(x + dx, y + dy), out var other))
                    {
                        continue;
                    }

                    // A diagonal link across a corner would cut the corner short.
                    if (dx != 0 && dy != 0 &&
                        (cellIndices.ContainsKey(PackCell(x + dx, y)) ||
                            cellIndices.ContainsKey(PackCell(x, y + dy))))
                    {
                        continue;
                    }

                    var sector = (int)Math.Round(Math.Atan2(dy, dx) / (Math.PI / 4)) & 7;
                    if (distanceSquared < nearestDistance[sector])
                    {
                        nearestDistance[sector] = distanceSquared;
                        nearest[sector] = other;
                    }
                }
            }

            for (var sector = 0; sector < nearest.Length; sector++)
            {
                var other = nearest[sector];
                if (other < 0)
                {
                    continue;
                }

                var a = Math.Min(i, other);
                var b = Math.Max(i, other);
                var key = PackOrderedPair(a, b);
                if (edgeKeys.Add(key))
                {
                    edges.Add((a, b));
                }
            }
        }

        return edges;
    }

    private static void TraceLine(
        int startNode,
        int firstEdge,
        List<(int A, int B)> edges,
        List<int>[] adjacency,
        bool[] used,
        List<int> cellX,
        List<int> cellY,
        List<PointF[]> lines)
    {
        var nodes = new List<int> { startNode };
        var current = startNode;
        var edge = firstEdge;
        while (edge >= 0)
        {
            used[edge] = true;
            var next = edges[edge].A == current ? edges[edge].B : edges[edge].A;
            nodes.Add(next);
            edge = PickNextEdge(next, current, edges, adjacency, used, cellX, cellY);
            current = next;
        }

        if (nodes.Count < 2)
        {
            return;
        }

        var points = new PointF[nodes.Count];
        for (var i = 0; i < nodes.Count; i++)
        {
            points[i] = ToWorld(cellX[nodes[i]], cellY[nodes[i]]);
        }

        lines.Add(Simplify(points));
    }

    private static int PickNextEdge(
        int node,
        int previous,
        List<(int A, int B)> edges,
        List<int>[] adjacency,
        bool[] used,
        List<int> cellX,
        List<int> cellY)
    {
        var incomingX = cellX[node] - cellX[previous];
        var incomingY = cellY[node] - cellY[previous];
        var incomingLength = Math.Sqrt(incomingX * incomingX + incomingY * incomingY);
        var bestEdge = -1;
        var bestDot = double.NegativeInfinity;
        foreach (var candidate in adjacency[node])
        {
            if (used[candidate])
            {
                continue;
            }

            var other = edges[candidate].A == node ? edges[candidate].B : edges[candidate].A;
            var outgoingX = cellX[other] - cellX[node];
            var outgoingY = cellY[other] - cellY[node];
            var outgoingLength = Math.Sqrt(outgoingX * outgoingX + outgoingY * outgoingY);
            var dot = (incomingX * outgoingX + incomingY * outgoingY) /
                (incomingLength * outgoingLength + 1e-9);
            if (dot > bestDot)
            {
                bestDot = dot;
                bestEdge = candidate;
            }
        }

        return bestEdge;
    }

    private static PointF[] Simplify(PointF[] points)
    {
        if (points.Length <= 2)
        {
            return points;
        }

        var toleranceSquared = (float)(SimplifyTolerance * SimplifyTolerance);
        var keep = new bool[points.Length];
        keep[0] = true;
        keep[^1] = true;
        var pending = new Stack<(int Start, int End)>();
        pending.Push((0, points.Length - 1));
        while (pending.Count > 0)
        {
            var (start, end) = pending.Pop();
            var maxDistanceSquared = 0f;
            var farthest = -1;
            for (var i = start + 1; i < end; i++)
            {
                var distanceSquared = PointToSegmentDistanceSquared(points[i], points[start], points[end]);
                if (distanceSquared > maxDistanceSquared)
                {
                    maxDistanceSquared = distanceSquared;
                    farthest = i;
                }
            }

            if (farthest < 0 || maxDistanceSquared <= toleranceSquared)
            {
                continue;
            }

            keep[farthest] = true;
            pending.Push((start, farthest));
            pending.Push((farthest, end));
        }

        var count = 0;
        for (var i = 0; i < keep.Length; i++)
        {
            if (keep[i])
            {
                count++;
            }
        }

        var simplified = new PointF[count];
        var write = 0;
        for (var i = 0; i < keep.Length; i++)
        {
            if (keep[i])
            {
                simplified[write++] = points[i];
            }
        }

        return simplified;
    }

    private static float PointToSegmentDistanceSquared(PointF point, PointF start, PointF end)
    {
        var segmentX = end.X - start.X;
        var segmentY = end.Y - start.Y;
        var lengthSquared = segmentX * segmentX + segmentY * segmentY;
        if (lengthSquared <= float.Epsilon)
        {
            var deltaX = point.X - start.X;
            var deltaY = point.Y - start.Y;
            return deltaX * deltaX + deltaY * deltaY;
        }

        var t = ((point.X - start.X) * segmentX + (point.Y - start.Y) * segmentY) / lengthSquared;
        t = Math.Clamp(t, 0f, 1f);
        var closestX = start.X + t * segmentX;
        var closestY = start.Y + t * segmentY;
        var offsetX = point.X - closestX;
        var offsetY = point.Y - closestY;
        return offsetX * offsetX + offsetY * offsetY;
    }

    private static PointF ToWorld(int cellX, int cellY) =>
        new(
            (float)(SlamSimulator.GridOriginX + cellX * SlamSimulator.GridResolution),
            (float)(SlamSimulator.GridOriginY + cellY * SlamSimulator.GridResolution));

    private static long PackCell(int x, int y) => ((long)x << 32) | (uint)y;

    private static long PackOrderedPair(int a, int b) => ((long)a << 32) | (uint)b;

    private sealed class HoughScratch
    {
        public int[] Accumulator { get; } = new int[HoughAngleBins * HoughRhoBins];
        public List<(double T, int Index)> Projections { get; } = new();
    }
}

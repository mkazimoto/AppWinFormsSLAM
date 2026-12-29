using System.Drawing;

namespace LidarSlamDemo;

internal static class WallLineBuilder
{
    private const double MaxWallGap = 0.15;
    private const double SimplifyTolerance = SlamSimulator.GridResolution * 2;

    public static IReadOnlyList<PointF[]> Build(IReadOnlyList<PointF> wallPoints)
    {
        if (wallPoints.Count == 0)
        {
            return Array.Empty<PointF[]>();
        }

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
}

using System.Drawing;

namespace LidarSlamDemo;

internal static class InitialWallAlignment
{
    private const int AngleSteps = 180;
    private const int MaximumSamples = 1200;
    private const int MinimumPoints = 7;
    private const double DistanceBin = 0.08;
    private const double MinimumLength = 0.6;
    private const double CornerTolerance = 0.25;
    private const int RefineSteps = 60;
    private const double RefineStep = Math.PI / 720;
    private const double RefineBin = 0.03;

    public static bool TryFindRotation(IReadOnlyList<PointF> points, out double rotation)
    {
        rotation = 0;
        if (points.Count < MinimumPoints * 2)
        {
            return false;
        }

        var stride = Math.Max(1, (points.Count + MaximumSamples - 1) / MaximumSamples);
        var bestScore = 0;
        var bestError = double.PositiveInfinity;
        for (var step = 0; step < AngleSteps; step++)
        {
            var angle = step * Math.PI / (2 * AngleSteps);
            var c = Math.Cos(angle);
            var s = Math.Sin(angle);
            var horizontal = new Dictionary<int, Line>();
            var vertical = new Dictionary<int, Line>();
            var horizontalRuns = new Dictionary<int, List<(double Start, double End)>>();
            var verticalRuns = new Dictionary<int, List<(double Start, double End)>>();
            for (var i = 0; i < points.Count; i += stride)
            {
                var x = c * points[i].X + s * points[i].Y;
                var y = -s * points[i].X + c * points[i].Y;
                AddPoint(horizontal, y, x);
                AddPoint(vertical, x, y);
            }

            foreach (var (horizontalBin, h) in horizontal)
            {
                if (!h.IsWall)
                {
                    continue;
                }

                foreach (var (verticalBin, v) in vertical)
                {
                    var score = h.Count + v.Count;
                    var error = h.SquaredError + v.SquaredError;
                    if (!v.IsWall || score < bestScore || (score == bestScore && error >= bestError))
                    {
                        continue;
                    }

                    var cornerX = verticalBin * DistanceBin;
                    var cornerY = horizontalBin * DistanceBin;
                    if (cornerX < h.Min - CornerTolerance || cornerX > h.Max + CornerTolerance ||
                        cornerY < v.Min - CornerTolerance || cornerY > v.Max + CornerTolerance ||
                        !HasContinuousWall(horizontalRuns, points, stride, c, s, horizontalBin, cornerX, true) ||
                        !HasContinuousWall(verticalRuns, points, stride, c, s, verticalBin, cornerY, false))
                    {
                        continue;
                    }

                    bestScore = score;
                    bestError = error;
                    rotation = angle > Math.PI / 4 ? Math.PI / 2 - angle : -angle;
                }
            }
        }

        if (bestScore == 0)
        {
            return false;
        }

        rotation = Refine(points, stride, rotation);
        return true;
    }

    // The wide bins that find a corner also accept tilted walls, so this pins down their actual direction:
    // the angle that concentrates the points into the fewest rows and columns.
    private static double Refine(IReadOnlyList<PointF> points, int stride, double rotation) =>
        Enumerable.Range(-RefineSteps, 2 * RefineSteps + 1)
            .Select(step => rotation + step * RefineStep)
            .MaxBy(angle => Sharpness(points, stride, angle));

    private static double Sharpness(IReadOnlyList<PointF> points, int stride, double angle)
    {
        var c = Math.Cos(angle);
        var s = Math.Sin(angle);
        var columns = new Dictionary<int, double>();
        var rows = new Dictionary<int, double>();
        for (var i = 0; i < points.Count; i += stride)
        {
            Spread(columns, c * points[i].X - s * points[i].Y);
            Spread(rows, s * points[i].X + c * points[i].Y);
        }

        return columns.Values.Sum(weight => weight * weight) + rows.Values.Sum(weight => weight * weight);
    }

    // Sharing each point between two bins keeps the result independent of where the bin edges fall.
    private static void Spread(Dictionary<int, double> histogram, double value)
    {
        var position = value / RefineBin;
        var bin = (int)Math.Floor(position);
        var share = position - bin;
        histogram[bin] = histogram.GetValueOrDefault(bin) + 1 - share;
        histogram[bin + 1] = histogram.GetValueOrDefault(bin + 1) + share;
    }

    private static bool HasContinuousWall(
        Dictionary<int, List<(double Start, double End)>> cache,
        IReadOnlyList<PointF> points, int stride, double c, double s, int bin, double corner, bool horizontal)
    {
        // Many corner candidates share a wall, so its segments are computed only once per angle.
        if (!cache.TryGetValue(bin, out var runs))
        {
            cache.Add(bin, runs = FindRuns(points, stride, c, s, bin, horizontal));
        }

        foreach (var (start, end) in runs)
        {
            if (corner >= start - CornerTolerance && corner <= end + CornerTolerance)
            {
                return true;
            }
        }

        return false;
    }

    private static List<(double Start, double End)> FindRuns(
        IReadOnlyList<PointF> points, int stride, double c, double s, int bin, bool horizontal)
    {
        var positions = new List<double>();
        for (var i = 0; i < points.Count; i += stride)
        {
            var x = c * points[i].X + s * points[i].Y;
            var y = -s * points[i].X + c * points[i].Y;
            if ((int)Math.Round((horizontal ? y : x) / DistanceBin) == bin)
            {
                positions.Add(horizontal ? x : y);
            }
        }

        positions.Sort();
        var runs = new List<(double Start, double End)>();
        var start = 0;
        for (var end = 0; end < positions.Count; end++)
        {
            if (end + 1 < positions.Count && positions[end + 1] - positions[end] <= CornerTolerance)
            {
                continue;
            }

            if (end - start + 1 >= MinimumPoints && positions[end] - positions[start] >= MinimumLength)
            {
                runs.Add((positions[start], positions[end]));
            }

            start = end + 1;
        }

        return runs;
    }

    private static void AddPoint(Dictionary<int, Line> lines, double distance, double along)
    {
        var bin = (int)Math.Round(distance / DistanceBin);
        if (lines.TryGetValue(bin, out var line))
        {
            lines[bin] = new Line(line.Count + 1, Math.Min(line.Min, along), Math.Max(line.Max, along),
                line.Sum + distance, line.SumSquares + distance * distance);
        }
        else
        {
            lines.Add(bin, new Line(1, along, along, distance, distance * distance));
        }
    }

    private readonly record struct Line(int Count, double Min, double Max, double Sum, double SumSquares)
    {
        public bool IsWall => Count >= MinimumPoints && Max - Min >= MinimumLength;
        public double SquaredError => SumSquares - Sum * Sum / Count;
    }
}

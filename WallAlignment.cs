using System.Drawing;

namespace LidarSlamDemo;

internal static class WallAlignment
{
    private const int AngleSteps = 180;
    private const double DistanceBin = 0.08;
    private const double MinimumLength = 0.6;
    private const int MinimumPoints = 7;
    private const double CornerTolerance = 0.25;
    private const int MaximumSamples = 1200;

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
                        !HasContinuousWall(points, stride, c, s, horizontalBin, cornerX, horizontal: true) ||
                        !HasContinuousWall(points, stride, c, s, verticalBin, cornerY, horizontal: false))
                    {
                        continue;
                    }

                    bestScore = score;
                    bestError = error;
                    rotation = angle > Math.PI / 4 ? Math.PI / 2 - angle : -angle;
                }
            }
        }

        return bestScore > 0;
    }

    private static bool HasContinuousWall(
        IReadOnlyList<PointF> points, int stride, double c, double s, int bin, double corner, bool horizontal)
    {
        var positions = new List<double>();
        for (var i = 0; i < points.Count; i += stride)
        {
            var x = c * points[i].X + s * points[i].Y;
            var y = -s * points[i].X + c * points[i].Y;
            var distance = horizontal ? y : x;
            if ((int)Math.Round(distance / DistanceBin) == bin)
            {
                positions.Add(horizontal ? x : y);
            }
        }

        positions.Sort();
        var start = 0;
        for (var end = 0; end < positions.Count; end++)
        {
            if (end > 0 && positions[end] - positions[end - 1] > CornerTolerance)
            {
                start = end;
            }

            if (end - start + 1 >= MinimumPoints && positions[end] - positions[start] >= MinimumLength &&
                corner >= positions[start] - CornerTolerance && corner <= positions[end] + CornerTolerance)
            {
                return true;
            }
        }

        return false;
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

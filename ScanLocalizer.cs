using System.Drawing;

namespace LidarSlamDemo;

internal static class ScanLocalizer
{
    private const int MinimumPoints = 20;
    private const int MaximumSamples = 120;
    private const int CandidatesPerQuadrant = 3;
    private const double SearchRadius = 1;
    private const double SearchStep = 0.1;
    private const double AngleStep = Math.PI / 90;
    private const double DistinctDistance = 0.25;
    private const double CostLimit = 0.2;
    private const double InlierDistance = 0.1;
    private const double MinimumInliers = 0.6;
    private const double AmbiguityMargin = 0.08;
    private const double SymmetryCostTolerance = 0.0005;

    // The map is never changed here: the pose must fit the walls, not the other way around.
    public static bool TryLocate(
        IReadOnlyList<PointF> scan, Pose2D previous, double[] distances, out Pose2D pose, out double error)
    {
        pose = previous;
        error = double.NaN;
        if (scan.Count < MinimumPoints)
        {
            return false;
        }

        var stride = (scan.Count + MaximumSamples - 1) / MaximumSamples;
        var samples = scan.Where((_, index) => index % stride == 0).ToArray();
        if (InitialWallAlignment.TryFindRotation(scan, out var rotation))
        {
            var aligned = Enumerable.Range(0, 4)
                .SelectMany(quadrant => new[] { -1, 0, 1 }
                    .Select(offset => rotation + quadrant * Math.PI / 2 + offset * AngleStep));
            if (TrySearch(samples, previous, distances, aligned, out pose, out error))
            {
                return true;
            }
        }

        var allAngles = Enumerable.Range(0, (int)Math.Round(2 * Math.PI / AngleStep))
            .Select(step => previous.Theta + step * AngleStep);
        return TrySearch(samples, previous, distances, allAngles, out pose, out error);
    }

    private static bool TrySearch(
        PointF[] samples, Pose2D previous, double[] distances, IEnumerable<double> angles,
        out Pose2D pose, out double error)
    {
        pose = previous;
        error = double.NaN;

        var steps = (int)Math.Round(SearchRadius / SearchStep);
        var cellsPerStep = (int)Math.Round(SearchStep / SlamSimulator.GridResolution);
        var coarse = new List<Candidate>();
        var cellX = new int[samples.Length];
        var cellY = new int[samples.Length];
        foreach (var angle in angles)
        {
            // Every translation step is a whole number of cells, so each point is converted only once.
            var rotated = Rotate(samples, angle);
            for (var i = 0; i < rotated.Length; i++)
            {
                cellX[i] = ToCell(previous.X + rotated[i].X, SlamSimulator.GridOriginX);
                cellY[i] = ToCell(previous.Y + rotated[i].Y, SlamSimulator.GridOriginY);
            }

            var theta = Wrap(angle);
            for (var x = -steps; x <= steps; x++)
            {
                for (var y = -steps; y <= steps; y++)
                {
                    var candidate = new Pose2D(
                        previous.X + x * SearchStep, previous.Y + y * SearchStep, theta);
                    coarse.Add(Evaluate(cellX, cellY, x * cellsPerStep, y * cellsPerStep, candidate, distances));
                }
            }
        }

        // Keeping the best poses of every quadrant exposes symmetric solutions.
        var refined = coarse
            .GroupBy(candidate => (int)Math.Floor(Wrap(candidate.Pose.Theta - previous.Theta) / (Math.PI / 2) + 0.5) & 3)
            .SelectMany(group => SelectDistinct(group.OrderBy(candidate => candidate.Cost)))
            .Select(candidate => Refine(samples, candidate, distances))
            .ToList();
        var best = refined.MinBy(candidate => candidate.Cost);
        var chosen = refined
            .Where(candidate => candidate.Cost <= best.Cost + SymmetryCostTolerance &&
                AngleBetween(candidate.Pose, best.Pose) > Math.PI / 4)
            .Append(best)
            .MinBy(candidate => AngleBetween(candidate.Pose, previous));

        if (chosen.Inliers < MinimumInliers || refined.Any(candidate =>
                AngleBetween(candidate.Pose, chosen.Pose) <= Math.PI / 4 &&
                Distance(candidate.Pose, chosen.Pose) > DistinctDistance - SearchStep / 2 &&
                candidate.Inliers >= chosen.Inliers - AmbiguityMargin))
        {
            return false;
        }

        pose = chosen.Pose;
        error = chosen.Cost;
        return true;
    }

    private static List<Candidate> SelectDistinct(IEnumerable<Candidate> ordered)
    {
        var selected = new List<Candidate>(CandidatesPerQuadrant);
        foreach (var candidate in ordered)
        {
            if (selected.All(other => Distance(candidate.Pose, other.Pose) > DistinctDistance))
            {
                selected.Add(candidate);
                if (selected.Count == CandidatesPerQuadrant)
                {
                    break;
                }
            }
        }

        return selected;
    }

    private static Candidate Refine(PointF[] samples, Candidate start, double[] distances)
    {
        var best = start;
        for (var angle = -2; angle <= 2; angle++)
        {
            var theta = Wrap(start.Pose.Theta + angle * AngleStep / 4);
            var rotated = Rotate(samples, theta);
            for (var x = -2; x <= 2; x++)
            {
                for (var y = -2; y <= 2; y++)
                {
                    var pose = new Pose2D(
                        start.Pose.X + x * SlamSimulator.GridResolution,
                        start.Pose.Y + y * SlamSimulator.GridResolution,
                        theta);
                    var candidate = Evaluate(rotated, pose, distances);
                    if (candidate.Cost < best.Cost)
                    {
                        best = candidate;
                    }
                }
            }
        }

        return best;
    }

    private static (double X, double Y)[] Rotate(PointF[] points, double angle)
    {
        var c = Math.Cos(angle);
        var s = Math.Sin(angle);
        return points.Select(point => (c * point.X - s * point.Y, s * point.X + c * point.Y)).ToArray();
    }

    private static Candidate Evaluate((double X, double Y)[] rotated, Pose2D pose, double[] distances)
    {
        var cost = 0d;
        var inliers = 0;
        foreach (var point in rotated)
        {
            var x = ToCell(pose.X + point.X, SlamSimulator.GridOriginX);
            var y = ToCell(pose.Y + point.Y, SlamSimulator.GridOriginY);
            Accumulate(x, y, distances, ref cost, ref inliers);
        }

        return new Candidate(pose, cost / rotated.Length, (double)inliers / rotated.Length);
    }

    private static Candidate Evaluate(
        int[] cellX, int[] cellY, int offsetX, int offsetY, Pose2D pose, double[] distances)
    {
        var cost = 0d;
        var inliers = 0;
        for (var i = 0; i < cellX.Length; i++)
        {
            Accumulate(cellX[i] + offsetX, cellY[i] + offsetY, distances, ref cost, ref inliers);
        }

        return new Candidate(pose, cost / cellX.Length, (double)inliers / cellX.Length);
    }

    private static int ToCell(double value, double origin) =>
        (int)Math.Round((value - origin) / SlamSimulator.GridResolution);

    private static void Accumulate(int x, int y, double[] distances, ref double cost, ref int inliers)
    {
        var distance = x >= 0 && x < SlamSimulator.GridWidth && y >= 0 && y < SlamSimulator.GridHeight
            ? distances[y * SlamSimulator.GridWidth + x]
            : double.MaxValue;
        cost += Math.Min(distance, CostLimit * CostLimit);
        if (distance <= InlierDistance * InlierDistance)
        {
            inliers++;
        }
    }

    private static double Distance(Pose2D first, Pose2D second) =>
        Math.Sqrt(Math.Pow(first.X - second.X, 2) + Math.Pow(first.Y - second.Y, 2));

    private static double AngleBetween(Pose2D first, Pose2D second) => Math.Abs(Wrap(first.Theta - second.Theta));

    private static double Wrap(double angle) => Math.IEEERemainder(angle, 2 * Math.PI);

    private readonly record struct Candidate(Pose2D Pose, double Cost, double Inliers);
}

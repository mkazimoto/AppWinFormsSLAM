using System.Drawing;

namespace LidarSlamDemo;

internal static class ScanLocalizer
{
    private const int MinimumPoints = 20;
    private const int MaximumSamples = 120;
    private const int CandidatesPerQuadrant = 3;
    private const int QuadrantPoolSize = 8;
    private const int LocalAngleSteps = 8;
    private const int RefineAngleSteps = 2;
    private const int RefineTranslationSteps = 2;
    private const double SearchRadius = 1;
    private const double SearchStep = 0.1;
    private const double AngleStep = Math.PI / 90;
    private const double DistinctDistance = 0.25;
    private const double DistinctDistanceSquared = DistinctDistance * DistinctDistance;
    private const double CostLimit = 0.2;
    private const double CostLimitSquared = CostLimit * CostLimit;
    private const double InlierDistance = 0.1;
    private const double InlierDistanceSquared = InlierDistance * InlierDistance;
    private const double MinimumInliers = 0.6;
    private const double AmbiguityMargin = 0.08;
    private const double SymmetryCostTolerance = 0.0005;
    private static readonly int FullRotationSteps = (int)Math.Round(2 * Math.PI / AngleStep);

    [ThreadStatic]
    private static SearchScratch? _cachedScratch;

    private static SearchScratch RentScratch(int sampleCount)
    {
        var cached = _cachedScratch;
        if (cached is null || cached.CellX.Length != sampleCount)
        {
            cached = new SearchScratch(sampleCount);
            _cachedScratch = cached;
        }

        return cached;
    }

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
        var sampleCount = (scan.Count + stride - 1) / stride;
        var scratch = RentScratch(sampleCount);
        var samples = scratch.Samples;
        for (var i = 0; i < sampleCount; i++)
        {
            samples[i] = scan[i * stride];
        }

        var angles = scratch.Angles;

        // Tracking looks near the previous heading first, so the corner search only runs when needed.
        var localCount = BuildLocalAngles(previous.Theta, angles);
        if (TrySearch(samples, previous, distances, angles.AsSpan(0, localCount), scratch, out pose, out error))
        {
            return true;
        }

        if (InitialWallAlignment.TryFindRotation(scan, out var rotation))
        {
            var alignedCount = BuildAlignedAngles(rotation, angles);
            if (TrySearch(samples, previous, distances, angles.AsSpan(0, alignedCount), scratch, out pose, out error))
            {
                return true;
            }
        }

        for (var step = 0; step < FullRotationSteps; step++)
        {
            angles[step] = previous.Theta + step * AngleStep;
        }

        return TrySearch(samples, previous, distances, angles.AsSpan(0, FullRotationSteps), scratch, out pose, out error);
    }

    private static int BuildLocalAngles(double previousTheta, double[] angles)
    {
        var count = 0;
        angles[count++] = previousTheta;
        for (var step = 1; step <= LocalAngleSteps; step++)
        {
            angles[count++] = previousTheta + step * AngleStep;
            angles[count++] = previousTheta - step * AngleStep;
        }

        return count;
    }

    private static int BuildAlignedAngles(double rotation, double[] angles)
    {
        var count = 0;
        for (var quadrant = 0; quadrant < 4; quadrant++)
        {
            var baseAngle = rotation + quadrant * Math.PI / 2;
            angles[count++] = baseAngle - AngleStep;
            angles[count++] = baseAngle;
            angles[count++] = baseAngle + AngleStep;
        }

        return count;
    }

    private static bool TrySearch(
        PointF[] samples, Pose2D previous, double[] distances, ReadOnlySpan<double> angles, SearchScratch scratch,
        out Pose2D pose, out double error)
    {
        pose = previous;
        error = double.NaN;

        var steps = (int)Math.Round(SearchRadius / SearchStep);
        var cellsPerStep = (int)Math.Round(SearchStep / SlamSimulator.GridResolution);
        var cellX = scratch.CellX;
        var cellY = scratch.CellY;
        var sampleCount = samples.Length;
        Array.Clear(scratch.QuadrantCounts);

        foreach (var angle in angles)
        {
            // Every translation step is a whole number of cells, so each point is converted only once.
            var c = Math.Cos(angle);
            var s = Math.Sin(angle);
            for (var i = 0; i < sampleCount; i++)
            {
                var point = samples[i];
                cellX[i] = ToCell(previous.X + c * point.X - s * point.Y, SlamSimulator.GridOriginX);
                cellY[i] = ToCell(previous.Y + s * point.X + c * point.Y, SlamSimulator.GridOriginY);
            }

            var theta = Wrap(angle);
            var quadrant = QuadrantOf(theta, previous.Theta);
            OfferCandidate(cellX, cellY, 0, 0, new Pose2D(previous.X, previous.Y, theta), distances, scratch, quadrant);
            for (var x = -steps; x <= steps; x++)
            {
                for (var y = -steps; y <= steps; y++)
                {
                    if (x == 0 && y == 0)
                    {
                        continue;
                    }

                    OfferCandidate(
                        cellX, cellY, x * cellsPerStep, y * cellsPerStep,
                        new Pose2D(previous.X + x * SearchStep, previous.Y + y * SearchStep, theta),
                        distances, scratch, quadrant);
                }
            }
        }

        // Keeping the best poses of every quadrant exposes symmetric solutions.
        var refined = scratch.Refined;
        var refinedCount = 0;
        for (var quadrant = 0; quadrant < 4; quadrant++)
        {
            var pool = scratch.QuadrantPool[quadrant];
            var count = Math.Min(scratch.QuadrantCounts[quadrant], CandidatesPerQuadrant);
            for (var i = 0; i < count; i++)
            {
                refined[refinedCount++] = Refine(samples, pool[i], distances, scratch);
            }
        }

        if (refinedCount == 0)
        {
            return false;
        }

        var best = refined[0];
        for (var i = 1; i < refinedCount; i++)
        {
            if (refined[i].Cost < best.Cost)
            {
                best = refined[i];
            }
        }

        var chosen = best;
        var chosenDelta = AngleBetween(best.Pose, previous);
        for (var i = 0; i < refinedCount; i++)
        {
            var candidate = refined[i];
            if (candidate.Cost > best.Cost + SymmetryCostTolerance ||
                AngleBetween(candidate.Pose, best.Pose) <= Math.PI / 4)
            {
                continue;
            }

            var delta = AngleBetween(candidate.Pose, previous);
            if (delta < chosenDelta)
            {
                chosen = candidate;
                chosenDelta = delta;
            }
        }

        if (chosen.Inliers < MinimumInliers)
        {
            return false;
        }

        for (var i = 0; i < refinedCount; i++)
        {
            var candidate = refined[i];
            if (AngleBetween(candidate.Pose, chosen.Pose) <= Math.PI / 4 &&
                Distance(candidate.Pose, chosen.Pose) > DistinctDistance - SearchStep / 2 &&
                candidate.Inliers >= chosen.Inliers - AmbiguityMargin)
            {
                return false;
            }
        }

        pose = chosen.Pose;
        error = chosen.Cost;
        return true;
    }

    private static void OfferCandidate(
        int[] cellX, int[] cellY, int offsetX, int offsetY, Pose2D pose, double[] distances,
        SearchScratch scratch, int quadrant)
    {
        var pool = scratch.QuadrantPool[quadrant];
        var count = scratch.QuadrantCounts[quadrant];
        var bound = count >= CandidatesPerQuadrant
            ? pool[CandidatesPerQuadrant - 1].Cost * cellX.Length
            : double.PositiveInfinity;

        var cost = 0d;
        var inliers = 0;
        var length = cellX.Length;
        for (var i = 0; i < length; i++)
        {
            var x = cellX[i] + offsetX;
            var y = cellY[i] + offsetY;
            var distance = x >= 0 && x < SlamSimulator.GridWidth && y >= 0 && y < SlamSimulator.GridHeight
                ? distances[y * SlamSimulator.GridWidth + x]
                : double.MaxValue;
            cost += distance < CostLimitSquared ? distance : CostLimitSquared;
            if (distance <= InlierDistanceSquared)
            {
                inliers++;
            }

            // A partial sum above the bound can only grow, so this candidate cannot enter the pool.
            if (cost >= bound)
            {
                return;
            }
        }

        InsertCandidate(scratch, quadrant, new Candidate(pose, cost / length, (double)inliers / length));
    }

    private static void InsertCandidate(SearchScratch scratch, int quadrant, Candidate candidate)
    {
        var pool = scratch.QuadrantPool[quadrant];
        var count = scratch.QuadrantCounts[quadrant];
        var insert = 0;
        while (insert < count && pool[insert].Cost <= candidate.Cost)
        {
            insert++;
        }

        if (insert == count && count == QuadrantPoolSize)
        {
            return;
        }

        var sorted = scratch.SortedPool;
        var merged = 0;
        for (var i = 0; i < count; i++)
        {
            if (i == insert)
            {
                sorted[merged++] = candidate;
            }

            sorted[merged++] = pool[i];
        }

        if (insert == count)
        {
            sorted[merged++] = candidate;
        }

        var kept = 0;
        for (var i = 0; i < merged && kept < QuadrantPoolSize; i++)
        {
            var value = sorted[i];
            var distinct = true;
            for (var j = 0; j < kept; j++)
            {
                if (DistanceSquared(value.Pose, pool[j].Pose) <= DistinctDistanceSquared)
                {
                    distinct = false;
                    break;
                }
            }

            if (distinct)
            {
                pool[kept++] = value;
            }
        }

        scratch.QuadrantCounts[quadrant] = kept;
    }

    private static Candidate Refine(PointF[] samples, Candidate start, double[] distances, SearchScratch scratch)
    {
        var best = start;
        var cellX = scratch.CellX;
        var cellY = scratch.CellY;
        var sampleCount = samples.Length;
        for (var angle = -RefineAngleSteps; angle <= RefineAngleSteps; angle++)
        {
            var theta = Wrap(start.Pose.Theta + angle * AngleStep / 4);
            var c = Math.Cos(theta);
            var s = Math.Sin(theta);
            for (var i = 0; i < sampleCount; i++)
            {
                var point = samples[i];
                cellX[i] = ToCell(start.Pose.X + c * point.X - s * point.Y, SlamSimulator.GridOriginX);
                cellY[i] = ToCell(start.Pose.Y + s * point.X + c * point.Y, SlamSimulator.GridOriginY);
            }

            for (var x = -RefineTranslationSteps; x <= RefineTranslationSteps; x++)
            {
                for (var y = -RefineTranslationSteps; y <= RefineTranslationSteps; y++)
                {
                    var pose = new Pose2D(
                        start.Pose.X + x * SlamSimulator.GridResolution,
                        start.Pose.Y + y * SlamSimulator.GridResolution,
                        theta);
                    var candidate = Evaluate(cellX, cellY, x, y, pose, distances);
                    if (candidate.Cost < best.Cost)
                    {
                        best = candidate;
                    }
                }
            }
        }

        return best;
    }

    private static Candidate Evaluate(
        int[] cellX, int[] cellY, int offsetX, int offsetY, Pose2D pose, double[] distances)
    {
        var cost = 0d;
        var inliers = 0;
        var length = cellX.Length;
        for (var i = 0; i < length; i++)
        {
            var x = cellX[i] + offsetX;
            var y = cellY[i] + offsetY;
            var distance = x >= 0 && x < SlamSimulator.GridWidth && y >= 0 && y < SlamSimulator.GridHeight
                ? distances[y * SlamSimulator.GridWidth + x]
                : double.MaxValue;
            cost += distance < CostLimitSquared ? distance : CostLimitSquared;
            if (distance <= InlierDistanceSquared)
            {
                inliers++;
            }
        }

        return new Candidate(pose, cost / length, (double)inliers / length);
    }

    private static int ToCell(double value, double origin) =>
        (int)Math.Round((value - origin) / SlamSimulator.GridResolution);

    private static int QuadrantOf(double theta, double previousTheta) =>
        (int)Math.Floor(Wrap(theta - previousTheta) / (Math.PI / 2) + 0.5) & 3;

    private static double Distance(Pose2D first, Pose2D second) =>
        Math.Sqrt(DistanceSquared(first, second));

    private static double DistanceSquared(Pose2D first, Pose2D second)
    {
        var dx = first.X - second.X;
        var dy = first.Y - second.Y;
        return dx * dx + dy * dy;
    }

    private static double AngleBetween(Pose2D first, Pose2D second) => Math.Abs(Wrap(first.Theta - second.Theta));

    private static double Wrap(double angle) => Math.IEEERemainder(angle, 2 * Math.PI);

    private readonly record struct Candidate(Pose2D Pose, double Cost, double Inliers);

    private sealed class SearchScratch
    {
        public SearchScratch(int sampleCount)
        {
            Samples = new PointF[sampleCount];
            CellX = new int[sampleCount];
            CellY = new int[sampleCount];
            for (var quadrant = 0; quadrant < QuadrantPool.Length; quadrant++)
            {
                QuadrantPool[quadrant] = new Candidate[QuadrantPoolSize];
            }
        }

        public PointF[] Samples { get; }
        public double[] Angles { get; } = new double[FullRotationSteps];
        public int[] CellX { get; }
        public int[] CellY { get; }
        public Candidate[][] QuadrantPool { get; } = new Candidate[4][];
        public int[] QuadrantCounts { get; } = new int[4];
        public Candidate[] SortedPool { get; } = new Candidate[QuadrantPoolSize + 1];
        public Candidate[] Refined { get; } = new Candidate[4 * CandidatesPerQuadrant];
    }
}

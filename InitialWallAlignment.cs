using System.Drawing;

namespace LidarSlamDemo;

internal static class InitialWallAlignment
{
    private const int AngleSteps = 360;
    private const int MaximumSamples = 1200;
    private const int MinimumPoints = 7;
    private const double DistanceBin = 0.08;
    private const double MinimumLength = 0.6;
    private const double CornerTolerance = 0.25;
    private const int RefineSteps = 60;
    private const double RefineStep = Math.PI / 720;
    private const double RefineBin = 0.03;

    [ThreadStatic]
    private static PointF[]? _sampleBuffer;

    [ThreadStatic]
    private static SearchScratch? _cachedScratch;

    private static PointF[] RentSampleBuffer(int sampleCount)
    {
        var buffer = _sampleBuffer;
        if (buffer is null || buffer.Length != sampleCount)
        {
            buffer = new PointF[sampleCount];
            _sampleBuffer = buffer;
        }

        return buffer;
    }

    private static SearchScratch RentScratch(PointF[] sampled)
    {
        var cached = _cachedScratch;
        if (cached is null)
        {
            cached = new SearchScratch(sampled);
            _cachedScratch = cached;
            return cached;
        }

        cached.Prepare(sampled);
        return cached;
    }

    public static bool TryFindRotation(IReadOnlyList<PointF> points, out double rotation)
    {
        rotation = 0;
        if (points.Count < MinimumPoints * 2)
        {
            return false;
        }

        var stride = Math.Max(1, (points.Count + MaximumSamples - 1) / MaximumSamples);
        var sampleCount = (points.Count + stride - 1) / stride;
        var sampled = RentSampleBuffer(sampleCount);
        for (var i = 0; i < sampleCount; i++)
        {
            sampled[i] = points[i * stride];
        }

        var scratch = RentScratch(sampled);
        var bestScore = 0;
        var bestError = double.PositiveInfinity;
        for (var step = 0; step < AngleSteps; step++)
        {
            var angle = step * Math.PI / (2 * AngleSteps);
            var c = Math.Cos(angle);
            var s = Math.Sin(angle);
            scratch.BeginAngle();
            for (var i = 0; i < sampleCount; i++)
            {
                var point = sampled[i];
                scratch.AddSample(i, c * point.X + s * point.Y, -s * point.X + c * point.Y);
            }

            var horizontalWallCount = 0;
            var horizontalTouched = scratch.HorizontalTouched;
            var horizontalCount = scratch.HorizontalTouchedCount;
            var horizontalWalls = scratch.HorizontalWalls;
            for (var hi = 0; hi < horizontalCount; hi++)
            {
                var index = horizontalTouched[hi];
                if (scratch.Horizontal[index].IsWall)
                {
                    horizontalWalls[horizontalWallCount++] = index;
                }
            }

            var verticalWallCount = 0;
            var verticalTouched = scratch.VerticalTouched;
            var verticalCount = scratch.VerticalTouchedCount;
            var verticalWalls = scratch.VerticalWalls;
            for (var vi = 0; vi < verticalCount; vi++)
            {
                var index = verticalTouched[vi];
                if (scratch.Vertical[index].IsWall)
                {
                    verticalWalls[verticalWallCount++] = index;
                }
            }

            for (var hi = 0; hi < horizontalWallCount; hi++)
            {
                var horizontalIndex = horizontalWalls[hi];
                var h = scratch.Horizontal[horizontalIndex];
                for (var vi = 0; vi < verticalWallCount; vi++)
                {
                    var verticalIndex = verticalWalls[vi];
                    var v = scratch.Vertical[verticalIndex];
                    var score = h.Count + v.Count;
                    if (score < bestScore)
                    {
                        continue;
                    }

                    var error = h.SquaredError + v.SquaredError;
                    if (score == bestScore && error >= bestError)
                    {
                        continue;
                    }

                    var cornerX = (verticalIndex - scratch.Offset) * DistanceBin;
                    var cornerY = (horizontalIndex - scratch.Offset) * DistanceBin;
                    if (cornerX < h.Min - CornerTolerance || cornerX > h.Max + CornerTolerance ||
                        cornerY < v.Min - CornerTolerance || cornerY > v.Max + CornerTolerance ||
                        !scratch.HasContinuousWall(horizontalIndex, cornerX, horizontal: true) ||
                        !scratch.HasContinuousWall(verticalIndex, cornerY, horizontal: false))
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

        rotation = Refine(scratch, sampled, rotation);
        return true;
    }

    // The wide bins that find a corner also accept tilted walls, so this pins down their actual direction:
    // the angle that concentrates the points into the fewest rows and columns.
    private static double Refine(SearchScratch scratch, PointF[] sampled, double rotation)
    {
        var bestAngle = rotation;
        var bestScore = double.NegativeInfinity;
        for (var step = -RefineSteps; step <= RefineSteps; step++)
        {
            var angle = rotation + step * RefineStep;
            var score = scratch.Sharpness(sampled, angle);
            if (score > bestScore)
            {
                bestScore = score;
                bestAngle = angle;
            }
        }

        return bestAngle;
    }

    private readonly record struct Line(int Count, double Min, double Max, double Sum, double SumSquares)
    {
        public bool IsWall => Count >= MinimumPoints && Max - Min >= MinimumLength;
        public double SquaredError => SumSquares - Sum * Sum / Count;
    }

    private sealed class SearchScratch
    {
        private int _offset;
        private int _refineOffset;
        private int _sampleCount;
        private double[] _rotatedX = [];
        private double[] _rotatedY = [];
        private double[] _columns = [];
        private double[] _rows = [];
        private bool[] _columnPresent = [];
        private bool[] _rowPresent = [];
        private int[] _columnTouched = [];
        private int[] _rowTouched = [];
        private readonly List<double> _positions = new(MaximumSamples);
        private int _columnTouchedCount;
        private int _rowTouchedCount;
        private int _angleStamp;

        public SearchScratch(PointF[] sampled)
        {
            Prepare(sampled);
        }

        public void Prepare(PointF[] sampled)
        {
            if (_rotatedX.Length > 0)
            {
                BeginAngle();
            }

            _columnTouchedCount = 0;
            _rowTouchedCount = 0;
            _sampleCount = sampled.Length;
            if (_rotatedX.Length < _sampleCount)
            {
                _rotatedX = new double[_sampleCount];
                _rotatedY = new double[_sampleCount];
            }

            var maxAbs = 0d;
            for (var i = 0; i < _sampleCount; i++)
            {
                maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(sampled[i].X), Math.Abs(sampled[i].Y)));
            }

            var maxCoordinate = maxAbs * Math.Sqrt(2);
            var offset = (int)Math.Ceiling(maxCoordinate / DistanceBin) + 2;
            if (offset > _offset)
            {
                _offset = offset;
                var bins = _offset * 2 + 1;
                Horizontal = new Line[bins];
                Vertical = new Line[bins];
                HorizontalTouched = new int[bins];
                VerticalTouched = new int[bins];
                HorizontalWalls = new int[bins];
                VerticalWalls = new int[bins];
                HorizontalRuns = new List<(double Start, double End)>[bins];
                VerticalRuns = new List<(double Start, double End)>[bins];
                HorizontalRunStamp = new int[bins];
                VerticalRunStamp = new int[bins];
                HorizontalTouchedCount = 0;
                VerticalTouchedCount = 0;
            }

            var refineOffset = (int)Math.Ceiling(maxCoordinate / RefineBin) + 4;
            if (refineOffset > _refineOffset)
            {
                _refineOffset = refineOffset;
                var refineBins = _refineOffset * 2 + 2;
                _columns = new double[refineBins];
                _rows = new double[refineBins];
                _columnPresent = new bool[refineBins];
                _rowPresent = new bool[refineBins];
                _columnTouched = new int[refineBins];
                _rowTouched = new int[refineBins];
            }
        }

        public int Offset => _offset;
        public Line[] Horizontal { get; private set; } = [];
        public Line[] Vertical { get; private set; } = [];
        public int[] HorizontalTouched { get; private set; } = [];
        public int[] VerticalTouched { get; private set; } = [];
        public int[] HorizontalWalls { get; private set; } = [];
        public int[] VerticalWalls { get; private set; } = [];
        public int HorizontalTouchedCount { get; private set; }
        public int VerticalTouchedCount { get; private set; }
        private List<(double Start, double End)>[] HorizontalRuns { get; set; } = [];
        private List<(double Start, double End)>[] VerticalRuns { get; set; } = [];
        private int[] HorizontalRunStamp { get; set; } = [];
        private int[] VerticalRunStamp { get; set; } = [];

        public void BeginAngle()
        {
            for (var i = 0; i < HorizontalTouchedCount; i++)
            {
                Horizontal[HorizontalTouched[i]] = default;
            }

            for (var i = 0; i < VerticalTouchedCount; i++)
            {
                Vertical[VerticalTouched[i]] = default;
            }

            HorizontalTouchedCount = 0;
            VerticalTouchedCount = 0;
            _angleStamp++;
        }

        public void AddSample(int index, double x, double y)
        {
            _rotatedX[index] = x;
            _rotatedY[index] = y;
            var horizontalIndex = (int)Math.Round(y / DistanceBin) + _offset;
            if ((uint)horizontalIndex < (uint)Horizontal.Length)
            {
                var line = Horizontal[horizontalIndex];
                if (line.Count == 0)
                {
                    HorizontalTouched[HorizontalTouchedCount++] = horizontalIndex;
                    Horizontal[horizontalIndex] = new Line(1, x, x, y, y * y);
                }
                else
                {
                    Horizontal[horizontalIndex] = new Line(
                        line.Count + 1, Math.Min(line.Min, x), Math.Max(line.Max, x), line.Sum + y, line.SumSquares + y * y);
                }
            }

            var verticalIndex = (int)Math.Round(x / DistanceBin) + _offset;
            if ((uint)verticalIndex < (uint)Vertical.Length)
            {
                var line = Vertical[verticalIndex];
                if (line.Count == 0)
                {
                    VerticalTouched[VerticalTouchedCount++] = verticalIndex;
                    Vertical[verticalIndex] = new Line(1, y, y, x, x * x);
                }
                else
                {
                    Vertical[verticalIndex] = new Line(
                        line.Count + 1, Math.Min(line.Min, y), Math.Max(line.Max, y), line.Sum + x, line.SumSquares + x * x);
                }
            }
        }

        public bool HasContinuousWall(int index, double corner, bool horizontal)
        {
            // Many corner candidates share a wall, so its segments are computed only once per angle.
            var runsByBin = horizontal ? HorizontalRuns : VerticalRuns;
            var stamps = horizontal ? HorizontalRunStamp : VerticalRunStamp;
            var runs = runsByBin[index];
            if (stamps[index] != _angleStamp)
            {
                runs ??= new List<(double Start, double End)>();
                runs.Clear();
                FindRuns(index - _offset, horizontal, runs);
                runsByBin[index] = runs;
                stamps[index] = _angleStamp;
            }

            foreach (var (start, end) in runs!)
            {
                if (corner >= start - CornerTolerance && corner <= end + CornerTolerance)
                {
                    return true;
                }
            }

            return false;
        }

        public double Sharpness(PointF[] sampled, double angle)
        {
            var c = Math.Cos(angle);
            var s = Math.Sin(angle);
            for (var i = 0; i < sampled.Length; i++)
            {
                var point = sampled[i];
                Spread(_columns, _columnPresent, _columnTouched, ref _columnTouchedCount, c * point.X - s * point.Y);
                Spread(_rows, _rowPresent, _rowTouched, ref _rowTouchedCount, s * point.X + c * point.Y);
            }

            var score = 0d;
            for (var i = 0; i < _columnTouchedCount; i++)
            {
                var index = _columnTouched[i];
                var weight = _columns[index];
                score += weight * weight;
                _columns[index] = 0;
                _columnPresent[index] = false;
            }

            for (var i = 0; i < _rowTouchedCount; i++)
            {
                var index = _rowTouched[i];
                var weight = _rows[index];
                score += weight * weight;
                _rows[index] = 0;
                _rowPresent[index] = false;
            }

            _columnTouchedCount = 0;
            _rowTouchedCount = 0;
            return score;
        }

        private void Spread(double[] histogram, bool[] present, int[] touched, ref int touchedCount, double value)
        {
            var position = value / RefineBin;
            var bin = (int)Math.Floor(position);
            var share = position - bin;
            var index = bin + _refineOffset;
            if ((uint)index >= (uint)(histogram.Length - 1))
            {
                return;
            }

            if (!present[index])
            {
                present[index] = true;
                touched[touchedCount++] = index;
            }

            histogram[index] += 1 - share;
            var next = index + 1;
            if (!present[next])
            {
                present[next] = true;
                touched[touchedCount++] = next;
            }

            histogram[next] += share;
        }

        private void FindRuns(int bin, bool horizontal, List<(double Start, double End)> runs)
        {
            var positions = _positions;
            positions.Clear();
            for (var i = 0; i < _sampleCount; i++)
            {
                var x = _rotatedX[i];
                var y = _rotatedY[i];
                if ((int)Math.Round((horizontal ? y : x) / DistanceBin) == bin)
                {
                    positions.Add(horizontal ? x : y);
                }
            }

            positions.Sort();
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
        }
    }
}

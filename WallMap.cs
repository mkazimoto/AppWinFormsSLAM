using System.Drawing;

namespace LidarSlamDemo;

// Shared wall and temporary obstacle detection used by the simulated mapping and by the ESP32 scans.
internal sealed class WallMap
{
    private const double MatchDistance = 0.55;
    private const double MatchDistanceSquared = MatchDistance * MatchDistance;
    private const double WallMergeDistance = 0.05;
    private const double WallMergeDistanceSquared = WallMergeDistance * WallMergeDistance;
    private const double WallCorrectionRangeRatio = 0.75;
    private const double WallCorrectionRangeScale = 0.02;
    private const double WallCorrectionMaxDistance = 0.12;
    private const byte MaxCellConfidence = 6;
    private const byte FixedWallConfidence = 3;
    private const double FreeSpaceEndpointClearance = 0.25;
    private const double FreeSpaceEndpointClearanceSquared = FreeSpaceEndpointClearance * FreeSpaceEndpointClearance;
    private const double DistanceTransformFar = 1e9;
    private const double DistanceCellLimit = 485;

    internal const double GridResolution = 0.025;
    internal const double GridOriginX = -7;
    internal const double GridOriginY = -6;
    internal const int GridWidth = 561;
    internal const int GridHeight = 481;

    private static readonly int MatchRadiusCells = (int)Math.Ceiling(MatchDistance / GridResolution);
    private static readonly int WallCorrectionRadiusCells = (int)Math.Ceiling(WallCorrectionMaxDistance / GridResolution);
    private static readonly int[] DistanceSquaredOffsets = CreateDistanceSquaredOffsets();

    private readonly List<PointF> _mapPoints = [];
    private readonly List<PointF> _wallPoints = [];
    private readonly List<PointF> _temporaryPoints = [];
    private readonly List<int> _occupiedCells = [];
    private readonly byte[] _confidence = new byte[GridWidth * GridHeight];
    // Smallest beam range that has supported each cell; closer beams are more precise and can correct it.
    private readonly float[] _cellRange = new float[GridWidth * GridHeight];
    private readonly int[] _lastHitStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastFreeStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastCreditedStamp = new int[GridWidth * GridHeight];
    private readonly int[] _lastAddedStamp = new int[GridWidth * GridHeight];
    private readonly List<int> _laserCells = new(GridWidth * GridHeight);
    private readonly bool[] _seenLaserCells = new bool[GridWidth * GridHeight];
    private readonly double[] _mapDistances = new double[GridWidth * GridHeight];
    private readonly double[] _distanceTransform = new double[GridWidth * GridHeight];
    private readonly double[] _distanceTransformTransposed = new double[GridHeight * GridWidth];
    private readonly double[] _mapDistancesTransposed = new double[GridHeight * GridWidth];
    private readonly int[] _processedStamp = new int[GridWidth * GridHeight];
    private readonly List<int> _addedCells = [];
    private int[] _endpointX = new int[LidarBeamSettings.MaxBeamCount];
    private int[] _endpointY = new int[LidarBeamSettings.MaxBeamCount];
    private float[] _endpointRange = new float[LidarBeamSettings.MaxBeamCount];
    private bool _mapListsDirty;
    private int _removedMinX;
    private int _removedMinY;
    private int _removedMaxX;
    private int _removedMaxY;
    private int _scanStamp;
    private DistanceLineScratch? _columnScratch;

    public IReadOnlyList<PointF> MapPoints => _mapPoints;
    public IReadOnlyList<PointF> WallPoints => _wallPoints;
    public IReadOnlyList<PointF> TemporaryPoints => _temporaryPoints;
    public int WallRevision { get; private set; }
    public int RemovedObstacleCells { get; private set; }
    public IReadOnlyList<int> LaserCells => _laserCells;
    public double[] MapDistances => _mapDistances;

    private static int[] CreateDistanceSquaredOffsets()
    {
        var offsets = new int[MatchRadiusCells * 2 + 1];
        for (var i = 0; i < offsets.Length; i++)
        {
            var offset = i - MatchRadiusCells;
            offsets[i] = offset * offset;
        }

        return offsets;
    }

    public void Reset()
    {
        _mapPoints.Clear();
        _wallPoints.Clear();
        WallRevision++;
        _temporaryPoints.Clear();
        _occupiedCells.Clear();
        Array.Clear(_confidence);
        Array.Clear(_cellRange);
        Array.Clear(_lastHitStamp);
        Array.Clear(_lastFreeStamp);
        Array.Clear(_lastCreditedStamp);
        Array.Clear(_lastAddedStamp);
        RemovedObstacleCells = 0;
        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        Array.Fill(_mapDistances, MatchDistanceSquared);
        _mapListsDirty = false;
        _addedCells.Clear();
    }

    public void Restore(int[] wallCells, int[] temporaryCells, int[] laserCells)
    {
        Array.Clear(_confidence);
        Array.Clear(_cellRange);
        Array.Clear(_lastHitStamp);
        Array.Clear(_lastFreeStamp);
        Array.Clear(_lastCreditedStamp);
        Array.Clear(_lastAddedStamp);
        _occupiedCells.Clear();
        _mapPoints.Clear();
        _wallPoints.Clear();
        _temporaryPoints.Clear();
        RemovedObstacleCells = 0;
        foreach (var index in wallCells)
        {
            _confidence[index] = MaxCellConfidence;
            _occupiedCells.Add(index);
        }

        foreach (var index in temporaryCells)
        {
            if (_confidence[index] != 0)
            {
                continue;
            }

            _confidence[index] = 1;
            _occupiedCells.Add(index);
        }

        _laserCells.Clear();
        Array.Clear(_seenLaserCells);
        foreach (var index in laserCells)
        {
            _seenLaserCells[index] = true;
            _laserCells.Add(index);
        }

        RebuildMapLists();
        _mapListsDirty = false;
        _addedCells.Clear();
        RebuildDistanceField();
    }

    public void CopyCellClassification(out int[] wallCells, out int[] temporaryCells)
    {
        var walls = new List<int>();
        var temporary = new List<int>();
        foreach (var index in _occupiedCells)
        {
            if (_confidence[index] >= FixedWallConfidence)
            {
                walls.Add(index);
            }
            else
            {
                temporary.Add(index);
            }
        }

        wallCells = walls.ToArray();
        temporaryCells = temporary.ToArray();
    }

    public void AddScan(IReadOnlyList<PointF> scan, Pose2D pose)
    {
        var stamp = ++_scanStamp;
        _addedCells.Clear();
        var c = Math.Cos(pose.Theta);
        var s = Math.Sin(pose.Theta);
        var originX = (int)Math.Round((pose.X - GridOriginX) / GridResolution);
        var originY = (int)Math.Round((pose.Y - GridOriginY) / GridResolution);
        var count = scan.Count;
        if (_endpointX.Length < count)
        {
            var capacity = Math.Max(count, _endpointX.Length * 2);
            _endpointX = new int[capacity];
            _endpointY = new int[capacity];
            _endpointRange = new float[capacity];
        }

        for (var i = 0; i < count; i++)
        {
            var point = scan[i];
            var worldX = pose.X + c * point.X - s * point.Y;
            var worldY = pose.Y + s * point.X + c * point.Y;
            var x = (int)Math.Round((worldX - GridOriginX) / GridResolution);
            var y = (int)Math.Round((worldY - GridOriginY) / GridResolution);
            _endpointX[i] = x;
            _endpointY[i] = y;
            _endpointRange[i] = (float)Math.Sqrt(point.X * point.X + point.Y * point.Y);
            if (x >= 0 && x < GridWidth && y >= 0 && y < GridHeight)
            {
                _lastHitStamp[y * GridWidth + x] = stamp;
            }
        }

        var added = false;
        for (var i = 0; i < count; i++)
        {
            var endpointX = _endpointX[i];
            var endpointY = _endpointY[i];
            if (endpointX < 0 || endpointX >= GridWidth || endpointY < 0 || endpointY >= GridHeight)
            {
                continue;
            }

            var index = endpointY * GridWidth + endpointX;
            if (_processedStamp[index] == stamp)
            {
                continue;
            }

            _processedStamp[index] = stamp;
            var range = _endpointRange[i];

            if (_confidence[index] > 0)
            {
                CreditHit(index, stamp);
                UpdateCellRange(index, range);
                continue;
            }

            var corrected = TryCorrectWall(endpointX, endpointY, range, stamp);
            if (corrected != 0)
            {
                _confidence[index] = corrected;
                _cellRange[index] = range;
                _occupiedCells.Add(index);
                _addedCells.Add(index);
                _lastHitStamp[index] = stamp;
                _lastCreditedStamp[index] = stamp;
                _lastAddedStamp[index] = stamp;
                added = true;
                continue;
            }

            // Hits just beside an existing surface reinforce it instead of creating a duplicate cell.
            // Cells added by this same scan stay distinct so measurements 2.5 cm apart keep their detail.
            var nearby = FindNearbyOccupiedCell(endpointX, endpointY, stamp);
            if (nearby >= 0)
            {
                CreditHit(nearby, stamp);
                continue;
            }

            if (_mapDistances[index] <= WallMergeDistanceSquared + 1e-6)
            {
                continue;
            }

            _confidence[index] = 1;
            _cellRange[index] = range;
            _occupiedCells.Add(index);
            _addedCells.Add(index);
            _lastHitStamp[index] = stamp;
            _lastCreditedStamp[index] = stamp;
            _lastAddedStamp[index] = stamp;
            added = true;
        }

        for (var i = 0; i < count; i++)
        {
            AddLaserCells(originX, originY, _endpointX[i], _endpointY[i], stamp);
        }

        var removed = false;
        if (_mapListsDirty)
        {
            removed = RebuildMapLists();
            _mapListsDirty = false;
        }
        else if (added)
        {
            AppendAddedCellsToMapLists();
        }

        if (removed)
        {
            if (!RebuildDistanceFieldForRemovedCells() && added)
            {
                UpdateDistanceFieldForAddedCells();
            }
        }
        else if (added)
        {
            UpdateDistanceFieldForAddedCells();
        }
    }

    private void AppendAddedCellsToMapLists()
    {
        foreach (var index in _addedCells)
        {
            if (_confidence[index] == 0)
            {
                continue;
            }

            var x = index % GridWidth;
            var y = index / GridWidth;
            var point = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mapPoints.Add(point);
            if (_confidence[index] >= FixedWallConfidence)
            {
                _wallPoints.Add(point);
                WallRevision++;
            }
            else
            {
                _temporaryPoints.Add(point);
            }
        }
    }

    // Adding a site can only lower distances within MatchDistance, so the full transform is not needed.
    private void UpdateDistanceFieldForAddedCells()
    {
        if (_addedCells.Count == 0)
        {
            return;
        }

        var offsets = DistanceSquaredOffsets;
        foreach (var index in _addedCells)
        {
            var centerX = index % GridWidth;
            var centerY = index / GridWidth;
            var minX = Math.Max(0, centerX - MatchRadiusCells);
            var maxX = Math.Min(GridWidth - 1, centerX + MatchRadiusCells);
            var minY = Math.Max(0, centerY - MatchRadiusCells);
            var maxY = Math.Min(GridHeight - 1, centerY + MatchRadiusCells);
            for (var y = minY; y <= maxY; y++)
            {
                var dy = y - centerY;
                var dySquared = dy * dy;
                if (dySquared * GridResolution * GridResolution >= MatchDistanceSquared)
                {
                    continue;
                }

                var rowStart = y * GridWidth;
                for (var x = minX; x <= maxX; x++)
                {
                    var distance =
                        (offsets[x - centerX + MatchRadiusCells] + dySquared) * GridResolution * GridResolution;
                    var position = rowStart + x;
                    if (distance < _mapDistances[position])
                    {
                        _mapDistances[position] = distance;
                    }
                }
            }
        }
    }

    // Removing a cell can only raise distances within MatchDistance of it, so only that area is recomputed.
    // Returns true when the full distance field was rebuilt instead of the local region.
    private bool RebuildDistanceFieldForRemovedCells()
    {
        if (_occupiedCells.Count == 0)
        {
            Array.Fill(_mapDistances, MatchDistanceSquared);
            return true;
        }

        var margin = MatchRadiusCells;
        var updateX0 = Math.Max(0, _removedMinX - margin);
        var updateX1 = Math.Min(GridWidth - 1, _removedMaxX + margin);
        var updateY0 = Math.Max(0, _removedMinY - margin);
        var updateY1 = Math.Min(GridHeight - 1, _removedMaxY + margin);
        var regionX0 = Math.Max(0, _removedMinX - 2 * margin);
        var regionX1 = Math.Min(GridWidth - 1, _removedMaxX + 2 * margin);
        var regionY0 = Math.Max(0, _removedMinY - 2 * margin);
        var regionY1 = Math.Min(GridHeight - 1, _removedMaxY + 2 * margin);
        var regionWidth = regionX1 - regionX0 + 1;
        var regionHeight = regionY1 - regionY0 + 1;
        if (regionWidth * regionHeight > GridWidth * GridHeight / 2)
        {
            RebuildDistanceField();
            return true;
        }

        // The row pass is the 1D squared distance to the nearest occupied cell of each row in the region.
        for (var y = regionY0; y <= regionY1; y++)
        {
            var rowStart = y * GridWidth;
            var last = -1;
            for (var x = regionX0; x <= regionX1; x++)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                    _distanceTransform[rowStart + x] = 0;
                }
                else if (last >= 0)
                {
                    var distance = x - last;
                    _distanceTransform[rowStart + x] = distance * distance;
                }
                else
                {
                    _distanceTransform[rowStart + x] = DistanceTransformFar;
                }
            }

            last = -1;
            for (var x = regionX1; x >= regionX0; x--)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                }
                else if (last >= 0)
                {
                    var distance = last - x;
                    var value = distance * distance;
                    if (value < _distanceTransform[rowStart + x])
                    {
                        _distanceTransform[rowStart + x] = value;
                    }
                }
            }
        }

        var scratch = _columnScratch ??= new DistanceLineScratch(GridHeight);
        for (var x = updateX0; x <= updateX1; x++)
        {
            var input = scratch.Input;
            for (var y = 0; y < regionHeight; y++)
            {
                input[y] = _distanceTransform[(regionY0 + y) * GridWidth + x];
            }

            TransformDistanceLine(input, regionHeight, scratch.Output, scratch.V, scratch.Z);
            var output = scratch.Output;
            for (var y = updateY0; y <= updateY1; y++)
            {
                var distance = output[y - regionY0] * GridResolution * GridResolution;
                _mapDistances[y * GridWidth + x] = distance > MatchDistanceSquared ? MatchDistanceSquared : distance;
            }
        }

        return false;
    }

    // Closer beams measure the same wall more accurately, so they reposition walls
    // that were defined by more distant beams instead of merely reinforcing them.
    private byte TryCorrectWall(int targetX, int targetY, double range, int stamp)
    {
        var bestCandidate = -1;
        var bestDistance = double.PositiveInfinity;
        var minY = Math.Max(0, targetY - WallCorrectionRadiusCells);
        var maxY = Math.Min(GridHeight - 1, targetY + WallCorrectionRadiusCells);
        var minX = Math.Max(0, targetX - WallCorrectionRadiusCells);
        var maxX = Math.Min(GridWidth - 1, targetX + WallCorrectionRadiusCells);
        for (var y = minY; y <= maxY; y++)
        {
            var dy = (y - targetY) * GridResolution;
            var dySquared = dy * dy;
            var rowStart = y * GridWidth;
            for (var x = minX; x <= maxX; x++)
            {
                var candidate = rowStart + x;
                if (_confidence[candidate] == 0 ||
                    _lastAddedStamp[candidate] == stamp ||
                    _lastHitStamp[candidate] == stamp)
                {
                    continue;
                }

                var definingRange = _cellRange[candidate];
                if (definingRange <= 0f || range >= definingRange * WallCorrectionRangeRatio)
                {
                    continue;
                }

                var gate = Math.Min(
                    WallCorrectionMaxDistance,
                    Math.Max(WallMergeDistance, definingRange * WallCorrectionRangeScale));
                var dx = (x - targetX) * GridResolution;
                var distance = dx * dx + dySquared;
                if (distance > gate * gate || distance >= bestDistance)
                {
                    continue;
                }

                bestDistance = distance;
                bestCandidate = candidate;
            }
        }

        if (bestCandidate < 0)
        {
            return 0;
        }

        var mergedConfidence = _confidence[bestCandidate];
        var mergeRadius = (int)Math.Ceiling(WallMergeDistance / GridResolution);
        var mergeMinY = Math.Max(0, targetY - mergeRadius);
        var mergeMaxY = Math.Min(GridHeight - 1, targetY + mergeRadius);
        var mergeMinX = Math.Max(0, targetX - mergeRadius);
        var mergeMaxX = Math.Min(GridWidth - 1, targetX + mergeRadius);
        for (var y = mergeMinY; y <= mergeMaxY; y++)
        {
            var dy = (y - targetY) * GridResolution;
            var dySquared = dy * dy;
            var rowStart = y * GridWidth;
            for (var x = mergeMinX; x <= mergeMaxX; x++)
            {
                var candidate = rowStart + x;
                if (_confidence[candidate] == 0 ||
                    _lastAddedStamp[candidate] == stamp ||
                    _lastHitStamp[candidate] == stamp)
                {
                    continue;
                }

                var definingRange = _cellRange[candidate];
                if (definingRange <= 0f || range >= definingRange * WallCorrectionRangeRatio)
                {
                    continue;
                }

                var dx = (x - targetX) * GridResolution;
                if (dx * dx + dySquared > WallMergeDistanceSquared + 1e-6)
                {
                    continue;
                }

                if (_confidence[candidate] > mergedConfidence)
                {
                    mergedConfidence = _confidence[candidate];
                }

                _confidence[candidate] = 0;
            }
        }

        if (_confidence[bestCandidate] != 0)
        {
            if (_confidence[bestCandidate] > mergedConfidence)
            {
                mergedConfidence = _confidence[bestCandidate];
            }

            _confidence[bestCandidate] = 0;
        }

        _mapListsDirty = true;
        return mergedConfidence;
    }

    private void UpdateCellRange(int index, double range)
    {
        var stored = _cellRange[index];
        if (stored <= 0f || range < stored)
        {
            _cellRange[index] = (float)range;
        }
    }

    private void CreditHit(int index, int stamp)
    {
        _lastHitStamp[index] = stamp;
        if (_lastCreditedStamp[index] == stamp)
        {
            return;
        }

        _lastCreditedStamp[index] = stamp;
        if (_confidence[index] < MaxCellConfidence)
        {
            if (_confidence[index] == FixedWallConfidence - 1)
            {
                _mapListsDirty = true;
            }

            _confidence[index]++;
        }
    }

    private int FindNearbyOccupiedCell(int x, int y, int stamp)
    {
        var radius = (int)Math.Ceiling(WallMergeDistance / GridResolution);
        var bestIndex = -1;
        var bestDistance = WallMergeDistanceSquared + 1e-6;
        for (var ny = Math.Max(0, y - radius); ny <= Math.Min(GridHeight - 1, y + radius); ny++)
        {
            for (var nx = Math.Max(0, x - radius); nx <= Math.Min(GridWidth - 1, x + radius); nx++)
            {
                var candidate = ny * GridWidth + nx;
                if (_confidence[candidate] == 0 || _lastAddedStamp[candidate] == stamp)
                {
                    continue;
                }

                var dx = (nx - x) * GridResolution;
                var dy = (ny - y) * GridResolution;
                var distance = dx * dx + dy * dy;
                if (distance <= bestDistance)
                {
                    bestDistance = distance;
                    bestIndex = candidate;
                }
            }
        }

        return bestIndex;
    }

    private void AddLaserCells(int x, int y, int endX, int endY, int stamp)
    {
        var dx = Math.Abs(endX - x);
        var dy = -Math.Abs(endY - y);
        var stepX = x < endX ? 1 : -1;
        var stepY = y < endY ? 1 : -1;
        var error = dx + dy;

        while (x != endX || y != endY)
        {
            if (x >= 0 && x < GridWidth && y >= 0 && y < GridHeight)
            {
                var index = y * GridWidth + x;
                if (!_seenLaserCells[index])
                {
                    _seenLaserCells[index] = true;
                    _laserCells.Add(index);
                }

                if (_confidence[index] > 0 &&
                    _lastHitStamp[index] != stamp &&
                    _lastFreeStamp[index] != stamp)
                {
                    var clearanceX = (endX - x) * GridResolution;
                    var clearanceY = (endY - y) * GridResolution;
                    if (clearanceX * clearanceX + clearanceY * clearanceY > FreeSpaceEndpointClearanceSquared)
                    {
                        _lastFreeStamp[index] = stamp;
                        var confidence = _confidence[index];
                        _confidence[index] = (byte)(confidence - 1);
                        if (confidence == FixedWallConfidence || confidence == 1)
                        {
                            _mapListsDirty = true;
                        }
                    }
                }
            }

            var doubledError = 2 * error;
            if (doubledError >= dy)
            {
                error += dy;
                x += stepX;
            }

            if (doubledError <= dx)
            {
                error += dx;
                y += stepY;
            }
        }
    }

    private bool RebuildMapLists()
    {
        var write = 0;
        var removed = 0;
        var removedMinX = int.MaxValue;
        var removedMinY = int.MaxValue;
        var removedMaxX = -1;
        var removedMaxY = -1;
        for (var read = 0; read < _occupiedCells.Count; read++)
        {
            var index = _occupiedCells[read];
            if (_confidence[index] == 0)
            {
                removed++;
                var x = index % GridWidth;
                var y = index / GridWidth;
                if (x < removedMinX)
                {
                    removedMinX = x;
                }

                if (x > removedMaxX)
                {
                    removedMaxX = x;
                }

                if (y < removedMinY)
                {
                    removedMinY = y;
                }

                if (y > removedMaxY)
                {
                    removedMaxY = y;
                }

                continue;
            }

            _occupiedCells[write++] = index;
        }

        if (write < _occupiedCells.Count)
        {
            _occupiedCells.RemoveRange(write, _occupiedCells.Count - write);
        }

        if (removed > 0)
        {
            _removedMinX = removedMinX;
            _removedMinY = removedMinY;
            _removedMaxX = removedMaxX;
            _removedMaxY = removedMaxY;
        }

        RemovedObstacleCells += removed;
        _mapPoints.Clear();
        _wallPoints.Clear();
        WallRevision++;
        _temporaryPoints.Clear();
        foreach (var index in _occupiedCells)
        {
            var x = index % GridWidth;
            var y = index / GridWidth;
            var point = new PointF(
                (float)(GridOriginX + x * GridResolution),
                (float)(GridOriginY + y * GridResolution));
            _mapPoints.Add(point);
            if (_confidence[index] >= FixedWallConfidence)
            {
                _wallPoints.Add(point);
            }
            else
            {
                _temporaryPoints.Add(point);
            }
        }

        return removed > 0;
    }

    public void RebuildDistanceField()
    {
        if (_occupiedCells.Count == 0)
        {
            Array.Fill(_mapDistances, MatchDistanceSquared);
            return;
        }

        // The row pass is the 1D squared distance to the nearest occupied cell of each row.
        for (var y = 0; y < GridHeight; y++)
        {
            var rowStart = y * GridWidth;
            var last = -1;
            for (var x = 0; x < GridWidth; x++)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                    _distanceTransform[rowStart + x] = 0;
                }
                else if (last >= 0)
                {
                    var distance = x - last;
                    _distanceTransform[rowStart + x] = distance * distance;
                }
                else
                {
                    _distanceTransform[rowStart + x] = DistanceTransformFar;
                }
            }

            last = -1;
            for (var x = GridWidth - 1; x >= 0; x--)
            {
                if (_confidence[rowStart + x] > 0)
                {
                    last = x;
                }
                else if (last >= 0)
                {
                    var distance = last - x;
                    var value = distance * distance;
                    if (value < _distanceTransform[rowStart + x])
                    {
                        _distanceTransform[rowStart + x] = value;
                    }
                }
            }
        }

        TransposeBlocks(_distanceTransform, _distanceTransformTransposed, GridWidth, GridHeight);

        var scratch = _columnScratch ??= new DistanceLineScratch(GridHeight);
        for (var x = 0; x < GridWidth; x++)
        {
            var lineStart = x * GridHeight;
            Array.Copy(_distanceTransformTransposed, lineStart, scratch.Input, 0, GridHeight);
            TransformDistanceLine(scratch.Input, GridHeight, scratch.Output, scratch.V, scratch.Z);
            var output = scratch.Output;
            for (var y = 0; y < GridHeight; y++)
            {
                var distance = output[y] * GridResolution * GridResolution;
                _mapDistancesTransposed[lineStart + y] = distance > MatchDistanceSquared ? MatchDistanceSquared : distance;
            }
        }

        TransposeBlocks(_mapDistancesTransposed, _mapDistances, GridHeight, GridWidth);
    }

    // Copies in tiles so both the read and the write stay cache friendly.
    private static void TransposeBlocks(double[] source, double[] destination, int width, int height)
    {
        const int block = 32;
        for (var y0 = 0; y0 < height; y0 += block)
        {
            var yEnd = Math.Min(y0 + block, height);
            for (var x0 = 0; x0 < width; x0 += block)
            {
                var xEnd = Math.Min(x0 + block, width);
                for (var y = y0; y < yEnd; y++)
                {
                    var rowStart = y * width;
                    for (var x = x0; x < xEnd; x++)
                    {
                        destination[x * height + y] = source[rowStart + x];
                    }
                }
            }
        }
    }

    private static void TransformDistanceLine(
        double[] input, int count, double[] output, int[] transformV, double[] transformZ)
    {
        var k = -1;
        for (var q = 0; q < count; q++)
        {
            var value = input[q];
            // Results above the clamp limit are indistinguishable, so those parabolas can be skipped.
            if (value > DistanceCellLimit)
            {
                continue;
            }

            if (k < 0)
            {
                k = 0;
                transformV[0] = q;
                transformZ[0] = double.NegativeInfinity;
                transformZ[1] = double.PositiveInfinity;
                continue;
            }

            var qTerm = value + (double)q * q;
            double intersection;
            while (true)
            {
                var r = transformV[k];
                intersection = (qTerm - (input[r] + (double)r * r)) / (2.0 * (q - r));
                if (intersection <= transformZ[k])
                {
                    k--;
                }
                else
                {
                    break;
                }
            }

            k++;
            transformV[k] = q;
            transformZ[k] = intersection;
            transformZ[k + 1] = double.PositiveInfinity;
        }

        if (k < 0)
        {
            Array.Fill(output, DistanceTransformFar, 0, count);
            return;
        }

        k = 0;
        for (var q = 0; q < count; q++)
        {
            while (transformZ[k + 1] < q)
            {
                k++;
            }

            var r = transformV[k];
            var difference = q - r;
            output[q] = difference * difference + input[r];
        }
    }

    private sealed class DistanceLineScratch
    {
        public DistanceLineScratch(int length)
        {
            Input = new double[length];
            Output = new double[length];
            V = new int[length];
            Z = new double[length + 1];
        }

        public double[] Input { get; }
        public double[] Output { get; }
        public int[] V { get; }
        public double[] Z { get; }
    }
}

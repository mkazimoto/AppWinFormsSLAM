using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Runtime.InteropServices;

namespace LidarSlamDemo;

internal sealed class MapCanvas : Control
{
    private static readonly Color BackgroundColor = Color.FromArgb(65, 75, 80);
    private static readonly Color LaserHistoryColor = Color.FromArgb(115, 125, 130);
    private static readonly Pen GridPen = new(Color.FromArgb(115, 125, 130), 1);
    private static readonly Pen AxisPen = new(Color.FromArgb(145, 155, 160), 1);
    private static readonly SolidBrush GridTextBrush = new(Color.FromArgb(220, 225, 228));
    private static readonly Font GridFont = new("Segoe UI", 8);
    private static readonly SolidBrush WallOutlineBrush = new(Color.FromArgb(14, 20, 26));
    private static readonly SolidBrush WallPointBrush = new(Color.Black);
    private static readonly Pen LegendWallPen = new(WallPointBrush.Color, 3);
    private static readonly SolidBrush TemporaryObstacleOutlineBrush = new(Color.FromArgb(80, 45, 10));
    private static readonly SolidBrush TemporaryObstacleBrush = new(Color.FromArgb(245, 150, 60));
    private static readonly Pen ScanPen = new(Color.White, 1);
    private static readonly Pen PlannedPathPen = new(Color.FromArgb(80, 200, 255), 2.5f)
    {
        LineJoin = LineJoin.Round,
        StartCap = LineCap.Round,
        EndCap = LineCap.Round
    };
    private static readonly Pen TraversedPathPen = new(Color.Red, 2.5f)
    {
        LineJoin = LineJoin.Round,
        StartCap = LineCap.Round,
        EndCap = LineCap.Round
    };
    private static readonly SolidBrush RobotBodyBrush = new(Color.FromArgb(98, 220, 140));
    private static readonly Pen RobotHaloPen = new(Color.FromArgb(150, 98, 220, 140), 3);
    private static readonly Pen RobotOutlinePen = new(Color.Black, 2);
    private static readonly SolidBrush RobotLabelBrush = new(Color.White);
    private static readonly SolidBrush RobotLabelBackgroundBrush = new(Color.FromArgb(220, 25, 34, 44));
    private static readonly Font RobotLabelFont = new("Segoe UI", 9, FontStyle.Bold);
    private static readonly SolidBrush LegendBackgroundBrush = new(Color.FromArgb(220, 25, 34, 44));
    private static readonly SolidBrush LegendHistoryBrush = new(Color.FromArgb(115, 125, 130));
    private static readonly SolidBrush LegendScanBrush = new(Color.White);
    private static readonly SolidBrush LegendTextBrush = new(Color.FromArgb(218, 226, 234));
    private static readonly Font LegendFont = new("Segoe UI", 9);
    private static readonly string[] GridLabels = CreateGridLabels();
    private readonly Bitmap _laserHistory = new(
        SlamSimulator.GridWidth, SlamSimulator.GridHeight, PixelFormat.Format32bppArgb);
    private IReadOnlyList<int> _laserCells = Array.Empty<int>();
    private IReadOnlyList<PointF> _wallPoints = Array.Empty<PointF>();
    private IReadOnlyList<PointF[]> _wallLines = Array.Empty<PointF[]>();
    private PointF[][] _wallLineScreen = Array.Empty<PointF[]>();
    private bool _wallLinesDirty = true;
    private int _wallRevision = -1;
    private Pen? _wallLinePen;
    private Pen? _wallOutlinePen;
    private float _wallPenCellSize = float.NaN;
    private IReadOnlyList<PointF> _plannedPath = Array.Empty<PointF>();
    private PointF[] _plannedPathScreen = Array.Empty<PointF>();
    private PointF[] _traversedPathScreen = Array.Empty<PointF>();
    private int _plannedPathTraversedPoints;
    private Bitmap? _scaledHistory;
    private float _scaledHistoryScale = float.NaN;
    private int _scaledHistoryLaserCount = -1;
    private string? _robotLabel;
    private SizeF _robotLabelSize;
    private Bitmap? _baseLayer;
    private bool _baseLayerDirty = true;
    private int _baseLayerLaserCount = -1;
    private float _baseLayerZoom = float.NaN;
    private PointF _baseLayerPan;
    private GraphicsPath? _legendPath;
    private int _legendPathLeft = int.MinValue;
    private Pen? _headingPen;
    private AdjustableArrowCap? _arrowCap;
    private float _headingPenScale = float.NaN;
    private int _drawnLaserCells;
    private float _zoomFactor = 1;
    private PointF _panOffset;
    private Point _lastMousePosition;
    private bool _isPanning;

    public MapCanvas()
    {
        SetStyle(
            ControlStyles.Selectable | ControlStyles.UserPaint | ControlStyles.AllPaintingInWmPaint |
            ControlStyles.OptimizedDoubleBuffer,
            true);
        DoubleBuffered = true;
        ResizeRedraw = true;
        BackColor = BackgroundColor;
        Dock = DockStyle.Fill;
        MinimumSize = new Size(400, 300);
        TabStop = true;
        ResetLaserHistory();
    }

    public IReadOnlyList<PointF> WallPoints
    {
        get => _wallPoints;
        set
        {
            if (!ReferenceEquals(_wallPoints, value))
            {
                _wallPoints = value;
                _wallLinesDirty = true;
                Invalidate();
            }
        }
    }

    public int WallRevision
    {
        get => _wallRevision;
        set
        {
            if (_wallRevision != value)
            {
                _wallRevision = value;
                _wallLinesDirty = true;
                Invalidate();
            }
        }
    }

    public IReadOnlyList<PointF> TemporaryPoints { get; set; } = Array.Empty<PointF>();

    public IReadOnlyList<int> LaserCells
    {
        get => _laserCells;
        set
        {
            if (!ReferenceEquals(_laserCells, value))
            {
                _laserCells = value;
                _drawnLaserCells = 0;
                _scaledHistoryLaserCount = -1;
                _baseLayerDirty = true;
            }
        }
    }

    public IReadOnlyList<PointF> CurrentScan { get; set; } = Array.Empty<PointF>();
    public Pose2D RobotPose { get; set; }
    public Pose2D ScanPose { get; set; }

    public IReadOnlyList<PointF> PlannedPath
    {
        get => _plannedPath;
        set
        {
            if (!ReferenceEquals(_plannedPath, value))
            {
                _plannedPath = value;
                Invalidate();
            }
        }
    }

    public int PlannedPathTraversedPoints
    {
        get => _plannedPathTraversedPoints;
        set
        {
            if (_plannedPathTraversedPoints != value)
            {
                _plannedPathTraversedPoints = value;
                Invalidate();
            }
        }
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        Render(e.Graphics, ClientSize);
    }

    internal void InvalidateBaseLayer() => _baseLayerDirty = true;

    internal void Render(Graphics graphics, Size size)
    {
        var scale = GetBaseScale(size.Width, size.Height) * _zoomFactor;
        if (scale <= 0)
        {
            return;
        }

        var center = new PointF(
            size.Width / 2f + _panOffset.X,
            size.Height / 2f + _panOffset.Y);
        DrawBaseLayer(graphics, size, center, scale);

        graphics.SmoothingMode = SmoothingMode.AntiAlias;
        DrawScan(graphics, center, scale);
        DrawWallPoints(graphics, center, scale);
        DrawTemporaryPoints(graphics, center, scale);
        DrawPlannedPath(graphics, center, scale);
        DrawLegend(graphics, size.Width);
        DrawRobot(graphics, center, scale, size);
    }

    private void DrawBaseLayer(Graphics graphics, Size size, PointF center, float scale)
    {
        if (_baseLayer is null ||
            _baseLayer.Width != size.Width || _baseLayer.Height != size.Height ||
            _baseLayerDirty || _baseLayerZoom != _zoomFactor || _baseLayerPan != _panOffset ||
            _baseLayerLaserCount != LaserCells.Count)
        {
            if (_baseLayer is null || _baseLayer.Width != size.Width || _baseLayer.Height != size.Height)
            {
                _baseLayer?.Dispose();
                _baseLayer = new Bitmap(size.Width, size.Height, PixelFormat.Format32bppPArgb);
            }

            using (var layer = Graphics.FromImage(_baseLayer))
            {
                layer.SmoothingMode = SmoothingMode.AntiAlias;
                layer.Clear(BackgroundColor);
                DrawGrid(layer, center, scale, size);
                DrawLaserHistory(layer, center, scale);
            }

            _baseLayerLaserCount = LaserCells.Count;
            _baseLayerZoom = _zoomFactor;
            _baseLayerPan = _panOffset;
            _baseLayerDirty = false;
        }

        var compositingMode = graphics.CompositingMode;
        graphics.CompositingMode = CompositingMode.SourceCopy;
        graphics.DrawImageUnscaled(_baseLayer, 0, 0);
        graphics.CompositingMode = compositingMode;
    }

    public void ResetLaserHistory()
    {
        using var graphics = Graphics.FromImage(_laserHistory);
        graphics.Clear(Color.FromArgb(0, 0, 0, 0));
        _drawnLaserCells = 0;
        _scaledHistoryLaserCount = -1;
        _baseLayerDirty = true;
    }

    public void ZoomIn() => SetZoomFactor(Math.Min(_zoomFactor * 1.25f, 4f));

    public void ZoomOut() => SetZoomFactor(Math.Max(_zoomFactor / 1.25f, 0.5f));

    protected override void OnMouseEnter(EventArgs e)
    {
        Focus();
        base.OnMouseEnter(e);
    }

    protected override void OnMouseDown(MouseEventArgs e)
    {
        if (e.Button == MouseButtons.Left)
        {
            Focus();
            _isPanning = true;
            _lastMousePosition = e.Location;
            Cursor = Cursors.SizeAll;
            Capture = true;
        }

        base.OnMouseDown(e);
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        if (_isPanning)
        {
            _panOffset.X += e.X - _lastMousePosition.X;
            _panOffset.Y += e.Y - _lastMousePosition.Y;
            _lastMousePosition = e.Location;
            Invalidate();
        }

        base.OnMouseMove(e);
    }

    protected override void OnMouseUp(MouseEventArgs e)
    {
        if (e.Button == MouseButtons.Left)
        {
            _isPanning = false;
            Capture = false;
            Cursor = Cursors.Default;
        }

        base.OnMouseUp(e);
    }

    protected override void OnMouseCaptureChanged(EventArgs e)
    {
        if (!Capture && _isPanning)
        {
            _isPanning = false;
            Cursor = Cursors.Default;
        }

        base.OnMouseCaptureChanged(e);
    }

    protected override void OnMouseWheel(MouseEventArgs e)
    {
        var steps = e.Delta / 120;
        if (steps != 0)
        {
            var zoomFactor = (float)Math.Clamp(_zoomFactor * Math.Pow(1.25, steps), 0.5, 4);
            SetZoomFactor(zoomFactor, e.Location);
        }

        base.OnMouseWheel(e);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _laserHistory.Dispose();
            _scaledHistory?.Dispose();
            _baseLayer?.Dispose();
            _legendPath?.Dispose();
            _headingPen?.Dispose();
            _arrowCap?.Dispose();
            _wallLinePen?.Dispose();
            _wallOutlinePen?.Dispose();
        }

        base.Dispose(disposing);
    }

    private static string[] CreateGridLabels()
    {
        var labels = new string[13];
        for (var i = 0; i < labels.Length; i++)
        {
            labels[i] = (i - 6).ToString();
        }

        return labels;
    }

    private void DrawGrid(Graphics graphics, PointF center, float scale, Size size)
    {
        for (var x = -6; x <= 6; x++)
        {
            var screenX = center.X + x * scale;
            graphics.DrawLine(x == 0 ? AxisPen : GridPen, screenX, 24, screenX, size.Height - 20);
            if (x != 0)
            {
                graphics.DrawString(GridLabels[x + 6], GridFont, GridTextBrush, screenX + 3, center.Y + 4);
            }
        }

        for (var y = -5; y <= 5; y++)
        {
            var screenY = center.Y - y * scale;
            graphics.DrawLine(y == 0 ? AxisPen : GridPen, 20, screenY, size.Width - 20, screenY);
            if (y != 0)
            {
                graphics.DrawString(GridLabels[y + 6], GridFont, GridTextBrush, center.X + 4, screenY + 2);
            }
        }

        graphics.DrawString("metros", GridFont, GridTextBrush, 20, size.Height - 22);
    }

    private void DrawWallPoints(Graphics graphics, PointF center, float scale)
    {
        if (_wallLinesDirty)
        {
            _wallLines = WallLineBuilder.Build(_wallPoints);
            _wallLineScreen = new PointF[_wallLines.Count][];
            for (var i = 0; i < _wallLines.Count; i++)
            {
                _wallLineScreen[i] = new PointF[_wallLines[i].Length];
            }

            _wallLinesDirty = false;
        }

        if (_wallLines.Count == 0)
        {
            return;
        }

        var cellSize = scale * (float)SlamSimulator.GridResolution;
        if (_wallLinePen is null || _wallOutlinePen is null || _wallPenCellSize != cellSize)
        {
            _wallLinePen?.Dispose();
            _wallOutlinePen?.Dispose();
            _wallLinePen = new Pen(WallPointBrush.Color, Math.Max(1.6f, cellSize * 1.4f))
            {
                LineJoin = LineJoin.Round,
                StartCap = LineCap.Round,
                EndCap = LineCap.Round
            };
            _wallOutlinePen = new Pen(WallOutlineBrush.Color, Math.Max(2.6f, cellSize * 2.2f))
            {
                LineJoin = LineJoin.Round,
                StartCap = LineCap.Round,
                EndCap = LineCap.Round
            };
            _wallPenCellSize = cellSize;
        }

        var outlineSize = cellSize * 1.7f;
        for (var i = 0; i < _wallLines.Count; i++)
        {
            var line = _wallLines[i];
            if (line.Length == 1)
            {
                var screen = ToScreen(line[0].X, line[0].Y, center, scale);
                graphics.FillRectangle(
                    WallOutlineBrush,
                    screen.X - outlineSize / 2,
                    screen.Y - outlineSize / 2,
                    outlineSize,
                    outlineSize);
                graphics.FillRectangle(
                    WallPointBrush,
                    screen.X - cellSize / 2,
                    screen.Y - cellSize / 2,
                    cellSize,
                    cellSize);
                continue;
            }

            var screenPoints = _wallLineScreen[i];
            for (var pointIndex = 0; pointIndex < line.Length; pointIndex++)
            {
                var point = line[pointIndex];
                screenPoints[pointIndex] = ToScreen(point.X, point.Y, center, scale);
            }

            graphics.DrawLines(_wallOutlinePen, screenPoints);
            graphics.DrawLines(_wallLinePen, screenPoints);
        }
    }

    private void DrawTemporaryPoints(Graphics graphics, PointF center, float scale) =>
        DrawPoints(graphics, TemporaryPoints, center, scale, TemporaryObstacleBrush, TemporaryObstacleOutlineBrush);

    private static void DrawPoints(
        Graphics graphics, IReadOnlyList<PointF> points, PointF center, float scale, Brush pointBrush, Brush outlineBrush)
    {
        var cellSize = scale * (float)SlamSimulator.GridResolution;
        var outlineSize = cellSize * 1.7f;
        var smoothingMode = graphics.SmoothingMode;
        graphics.SmoothingMode = SmoothingMode.None;
        foreach (var point in points)
        {
            var screen = ToScreen(point.X, point.Y, center, scale);
            graphics.FillRectangle(
                outlineBrush,
                screen.X - outlineSize / 2,
                screen.Y - outlineSize / 2,
                outlineSize,
                outlineSize);
            graphics.FillRectangle(pointBrush, screen.X - cellSize / 2, screen.Y - cellSize / 2, cellSize, cellSize);
        }

        graphics.SmoothingMode = smoothingMode;
    }

    private void DrawLaserHistory(Graphics graphics, PointF center, float scale)
    {
        if (_drawnLaserCells < LaserCells.Count)
        {
            var data = _laserHistory.LockBits(
                new Rectangle(0, 0, SlamSimulator.GridWidth, SlamSimulator.GridHeight),
                ImageLockMode.WriteOnly,
                PixelFormat.Format32bppArgb);
            try
            {
                var color = LaserHistoryColor.ToArgb();
                while (_drawnLaserCells < LaserCells.Count)
                {
                    var index = LaserCells[_drawnLaserCells++];
                    var x = index % SlamSimulator.GridWidth;
                    var y = SlamSimulator.GridHeight - 1 - index / SlamSimulator.GridWidth;
                    Marshal.WriteInt32(data.Scan0, y * data.Stride + x * 4, color);
                }
            }
            finally
            {
                _laserHistory.UnlockBits(data);
            }
        }

        var cellSize = (float)SlamSimulator.GridResolution * scale;
        var width = (int)Math.Ceiling(SlamSimulator.GridWidth * cellSize);
        var height = (int)Math.Ceiling(SlamSimulator.GridHeight * cellSize);
        if (width <= 0 || height <= 0)
        {
            return;
        }

        if (_scaledHistory is null || _scaledHistory.Width != width || _scaledHistory.Height != height)
        {
            _scaledHistory?.Dispose();
            _scaledHistory = new Bitmap(width, height, PixelFormat.Format32bppPArgb);
            _scaledHistoryScale = float.NaN;
        }

        if (_scaledHistoryScale != scale || _scaledHistoryLaserCount != _drawnLaserCells)
        {
            using (var scaled = Graphics.FromImage(_scaledHistory))
            {
                scaled.Clear(Color.FromArgb(0, 0, 0, 0));
                scaled.CompositingMode = CompositingMode.SourceCopy;
                scaled.InterpolationMode = InterpolationMode.NearestNeighbor;
                scaled.PixelOffsetMode = PixelOffsetMode.Half;
                scaled.DrawImage(_laserHistory, new Rectangle(0, 0, width, height));
            }

            _scaledHistoryScale = scale;
            _scaledHistoryLaserCount = _drawnLaserCells;
        }

        var left = center.X + (float)SlamSimulator.GridOriginX * scale - cellSize / 2;
        var top = center.Y - (float)(SlamSimulator.GridOriginY +
            (SlamSimulator.GridHeight - 1) * SlamSimulator.GridResolution) * scale - cellSize / 2;
        graphics.DrawImageUnscaled(_scaledHistory, (int)Math.Round(left), (int)Math.Round(top));
    }

    private void DrawPlannedPath(Graphics graphics, PointF center, float scale)
    {
        if (_plannedPath.Count < 2)
        {
            return;
        }

        if (_plannedPathScreen.Length != _plannedPath.Count)
        {
            _plannedPathScreen = new PointF[_plannedPath.Count];
        }

        for (var index = 0; index < _plannedPath.Count; index++)
        {
            var point = _plannedPath[index];
            _plannedPathScreen[index] = ToScreen(point.X, point.Y, center, scale);
        }

        graphics.DrawLines(PlannedPathPen, _plannedPathScreen);

        var traversed = Math.Clamp(_plannedPathTraversedPoints, 0, _plannedPath.Count);
        if (traversed == 0)
        {
            return;
        }

        if (_traversedPathScreen.Length != traversed + 1)
        {
            _traversedPathScreen = new PointF[traversed + 1];
        }

        Array.Copy(_plannedPathScreen, _traversedPathScreen, traversed);
        _traversedPathScreen[traversed] = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        graphics.DrawLines(TraversedPathPen, _traversedPathScreen);
    }

    private void DrawScan(Graphics graphics, PointF center, float scale)
    {
        var origin = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var c = Math.Cos(ScanPose.Theta);
        var s = Math.Sin(ScanPose.Theta);
        var smoothingMode = graphics.SmoothingMode;
        graphics.SmoothingMode = SmoothingMode.None;
        foreach (var point in CurrentScan)
        {
            var worldX = ScanPose.X + c * point.X - s * point.Y;
            var worldY = ScanPose.Y + s * point.X + c * point.Y;
            var screen = ToScreen(worldX, worldY, center, scale);
            graphics.DrawLine(ScanPen, origin, screen);
        }

        graphics.SmoothingMode = smoothingMode;
    }

    private void DrawRobot(Graphics graphics, PointF center, float scale, Size size)
    {
        var position = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var robotScale = GetBaseScale(size.Width, size.Height);
        var headingLength = 0.42f * robotScale;
        var headingEnd = new PointF(
            position.X + (float)Math.Cos(RobotPose.Theta) * headingLength,
            position.Y - (float)Math.Sin(RobotPose.Theta) * headingLength);

        // The arrow cap depends on the canvas scale, so it is only rebuilt after a resize.
        if (_headingPen is null || _headingPenScale != robotScale)
        {
            _headingPen?.Dispose();
            _arrowCap?.Dispose();
            _arrowCap = new AdjustableArrowCap(0.06f * robotScale, 0.08f * robotScale);
            _headingPen = new Pen(Color.Red, 3) { CustomEndCap = _arrowCap };
            _headingPenScale = robotScale;
        }

        var bodyRadius = 0.16f * robotScale;
        var haloRadius = 0.26f * robotScale;
        var label = $"Robo: X {RobotPose.X:F2} m  Y {RobotPose.Y:F2} m";
        if (_robotLabel != label)
        {
            _robotLabel = label;
            _robotLabelSize = graphics.MeasureString(label, RobotLabelFont);
        }

        var labelSize = _robotLabelSize;
        var labelX = Math.Clamp(position.X + haloRadius + 4, 0, Math.Max(0, size.Width - labelSize.Width - 8));
        var labelY = Math.Clamp(position.Y + haloRadius + 4, 0, Math.Max(0, size.Height - labelSize.Height - 4));
        graphics.DrawEllipse(RobotHaloPen, position.X - haloRadius, position.Y - haloRadius, haloRadius * 2, haloRadius * 2);
        graphics.FillEllipse(RobotBodyBrush, position.X - bodyRadius, position.Y - bodyRadius, bodyRadius * 2, bodyRadius * 2);
        graphics.DrawLine(_headingPen, position, headingEnd);
        graphics.DrawEllipse(RobotOutlinePen, position.X - bodyRadius, position.Y - bodyRadius, bodyRadius * 2, bodyRadius * 2);
        graphics.FillRectangle(RobotLabelBackgroundBrush, labelX, labelY, labelSize.Width + 8, labelSize.Height + 4);
        graphics.DrawString(label, RobotLabelFont, RobotLabelBrush, labelX + 4, labelY + 2);
    }

    private void DrawLegend(Graphics graphics, int width)
    {
        var left = width - 228;
        if (_legendPath is null || _legendPathLeft != left)
        {
            _legendPath?.Dispose();
            _legendPath = CreateRoundedRectangle(new Rectangle(left, 16, 212, 170), 8);
            _legendPathLeft = left;
        }

        graphics.FillPath(LegendBackgroundBrush, _legendPath);
        graphics.DrawLine(LegendWallPen, left + 12, 35, left + 24, 35);
        graphics.DrawString("Paredes fixas", LegendFont, LegendTextBrush, left + 28, 27);
        graphics.FillEllipse(TemporaryObstacleBrush, left + 14, 53, 8, 8);
        graphics.DrawString("Obstáculos temporários", LegendFont, LegendTextBrush, left + 28, 49);
        graphics.FillEllipse(LegendHistoryBrush, left + 14, 75, 8, 8);
        graphics.DrawString("Feixes anteriores", LegendFont, LegendTextBrush, left + 28, 71);
        graphics.FillEllipse(LegendScanBrush, left + 14, 97, 8, 8);
        graphics.DrawString("Feixes atuais", LegendFont, LegendTextBrush, left + 28, 93);
        graphics.FillEllipse(RobotBodyBrush, left + 14, 119, 8, 8);
        graphics.DrawString("Robo estimado", LegendFont, LegendTextBrush, left + 28, 115);
        graphics.DrawLine(PlannedPathPen, left + 12, 141, left + 24, 141);
        graphics.DrawString("Caminho planejado", LegendFont, LegendTextBrush, left + 28, 137);
        graphics.DrawLine(TraversedPathPen, left + 12, 163, left + 24, 163);
        graphics.DrawString("Caminho percorrido", LegendFont, LegendTextBrush, left + 28, 159);
    }

    private static GraphicsPath CreateRoundedRectangle(Rectangle bounds, int radius)
    {
        var path = new GraphicsPath();
        var diameter = radius * 2;
        path.AddArc(bounds.X, bounds.Y, diameter, diameter, 180, 90);
        path.AddArc(bounds.Right - diameter, bounds.Y, diameter, diameter, 270, 90);
        path.AddArc(bounds.Right - diameter, bounds.Bottom - diameter, diameter, diameter, 0, 90);
        path.AddArc(bounds.X, bounds.Bottom - diameter, diameter, diameter, 90, 90);
        path.CloseFigure();
        return path;
    }

    private static PointF ToScreen(double x, double y, PointF center, float scale) =>
        new(center.X + (float)x * scale, center.Y - (float)y * scale);

    private void SetZoomFactor(float zoomFactor, Point? anchor = null)
    {
        if (_zoomFactor == zoomFactor)
        {
            return;
        }

        if (anchor is Point position)
        {
            var baseCenterX = ClientSize.Width / 2f;
            var baseCenterY = ClientSize.Height / 2f;
            var centerX = baseCenterX + _panOffset.X;
            var centerY = baseCenterY + _panOffset.Y;
            var oldScale = GetBaseScale() * _zoomFactor;
            var worldX = (position.X - centerX) / oldScale;
            var worldY = (centerY - position.Y) / oldScale;
            var newScale = GetBaseScale() * zoomFactor;
            _panOffset = new PointF(
                position.X - baseCenterX - worldX * newScale,
                position.Y - baseCenterY + worldY * newScale);
        }

        _zoomFactor = zoomFactor;
        Invalidate();
    }

    private float GetBaseScale() => GetBaseScale(ClientSize.Width, ClientSize.Height);

    private static float GetBaseScale(float width, float height) =>
        Math.Min((width - 60f) / 12f, (height - 60f) / 10f);
}
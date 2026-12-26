using System.Drawing.Drawing2D;

namespace LidarSlamDemo;

internal sealed class MapCanvas : Control
{
    private static readonly Color BackgroundColor = Color.FromArgb(65, 75, 80);
    private static readonly Color LaserHistoryColor = Color.FromArgb(115, 125, 130);
    private static readonly Color WallOutlineColor = Color.FromArgb(14, 20, 26);
    private static readonly Color TemporaryObstacleColor = Color.FromArgb(245, 150, 60);
    private static readonly Color TemporaryObstacleOutlineColor = Color.FromArgb(80, 45, 10);
    private readonly Bitmap _laserHistory = new(SlamSimulator.GridWidth, SlamSimulator.GridHeight);
    private int _drawnLaserCells;
    private float _zoomFactor = 1;
    private PointF _panOffset;
    private Point _lastMousePosition;
    private bool _isPanning;

    public MapCanvas()
    {
        SetStyle(ControlStyles.Selectable, true);
        DoubleBuffered = true;
        BackColor = BackgroundColor;
        Dock = DockStyle.Fill;
        MinimumSize = new Size(400, 300);
        TabStop = true;
    }

    public IReadOnlyList<PointF> WallPoints { get; set; } = Array.Empty<PointF>();
    public IReadOnlyList<PointF> TemporaryPoints { get; set; } = Array.Empty<PointF>();
    public IReadOnlyList<int> LaserCells { get; set; } = Array.Empty<int>();
    public IReadOnlyList<PointF> CurrentScan { get; set; } = Array.Empty<PointF>();
    public Pose2D RobotPose { get; set; }
    public Pose2D ScanPose { get; set; }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
        e.Graphics.Clear(BackgroundColor);

        var scale = GetBaseScale() * _zoomFactor;
        if (scale <= 0)
        {
            return;
        }

        var center = new PointF(
            ClientSize.Width / 2f + _panOffset.X,
            ClientSize.Height / 2f + _panOffset.Y);
        DrawGrid(e.Graphics, center, scale);
        DrawLaserHistory(e.Graphics, center, scale);
        DrawScan(e.Graphics, center, scale);
        DrawWallPoints(e.Graphics, center, scale);
        DrawTemporaryPoints(e.Graphics, center, scale);
        DrawLegend(e.Graphics);
        DrawRobot(e.Graphics, center, scale);
    }

    public void ResetLaserHistory()
    {
        using var graphics = Graphics.FromImage(_laserHistory);
        graphics.Clear(Color.Transparent);
        _drawnLaserCells = 0;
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
        }

        base.Dispose(disposing);
    }

    private void DrawGrid(Graphics graphics, PointF center, float scale)
    {
        using var gridPen = new Pen(Color.FromArgb(115, 125, 130), 1);
        using var axisPen = new Pen(Color.FromArgb(145, 155, 160), 1);
        using var textBrush = new SolidBrush(Color.FromArgb(220, 225, 228));
        using var font = new Font("Segoe UI", 8);

        for (var x = -6; x <= 6; x++)
        {
            var screenX = center.X + x * scale;
            graphics.DrawLine(x == 0 ? axisPen : gridPen, screenX, 24, screenX, ClientSize.Height - 20);
            if (x != 0)
            {
                graphics.DrawString(x.ToString(), font, textBrush, screenX + 3, center.Y + 4);
            }
        }

        for (var y = -5; y <= 5; y++)
        {
            var screenY = center.Y - y * scale;
            graphics.DrawLine(y == 0 ? axisPen : gridPen, 20, screenY, ClientSize.Width - 20, screenY);
            if (y != 0)
            {
                graphics.DrawString(y.ToString(), font, textBrush, center.X + 4, screenY + 2);
            }
        }

        graphics.DrawString("metros", font, textBrush, 20, ClientSize.Height - 22);
    }

    private void DrawWallPoints(Graphics graphics, PointF center, float scale)
    {
        using var outlineBrush = new SolidBrush(WallOutlineColor);
        using var pointBrush = new SolidBrush(Color.Black);
        DrawPoints(graphics, WallPoints, center, scale, pointBrush, outlineBrush);
    }

    private void DrawTemporaryPoints(Graphics graphics, PointF center, float scale)
    {
        using var outlineBrush = new SolidBrush(TemporaryObstacleOutlineColor);
        using var pointBrush = new SolidBrush(TemporaryObstacleColor);
        DrawPoints(graphics, TemporaryPoints, center, scale, pointBrush, outlineBrush);
    }

    private static void DrawPoints(
        Graphics graphics, IReadOnlyList<PointF> points, PointF center, float scale, Brush pointBrush, Brush outlineBrush)
    {
        var cellSize = scale * (float)SlamSimulator.GridResolution;
        var outlineSize = cellSize * 1.7f;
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
    }

    private void DrawLaserHistory(Graphics graphics, PointF center, float scale)
    {
        while (_drawnLaserCells < LaserCells.Count)
        {
            var index = LaserCells[_drawnLaserCells++];
            var x = index % SlamSimulator.GridWidth;
            var y = index / SlamSimulator.GridWidth;
            _laserHistory.SetPixel(x, SlamSimulator.GridHeight - 1 - y, LaserHistoryColor);
        }

        var cellSize = (float)SlamSimulator.GridResolution * scale;
        var left = center.X + (float)SlamSimulator.GridOriginX * scale - cellSize / 2;
        var top = center.Y - (float)(SlamSimulator.GridOriginY +
            (SlamSimulator.GridHeight - 1) * SlamSimulator.GridResolution) * scale - cellSize / 2;
        var bounds = new RectangleF(
            left, top, SlamSimulator.GridWidth * cellSize, SlamSimulator.GridHeight * cellSize);
        var interpolation = graphics.InterpolationMode;
        var pixelOffset = graphics.PixelOffsetMode;
        graphics.InterpolationMode = InterpolationMode.NearestNeighbor;
        graphics.PixelOffsetMode = PixelOffsetMode.Half;
        graphics.DrawImage(_laserHistory, bounds);
        graphics.InterpolationMode = interpolation;
        graphics.PixelOffsetMode = pixelOffset;
    }

    private void DrawScan(Graphics graphics, PointF center, float scale)
    {
        using var scanPen = new Pen(Color.White, 1);
        var origin = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var c = Math.Cos(ScanPose.Theta);
        var s = Math.Sin(ScanPose.Theta);
        foreach (var point in CurrentScan)
        {
            var worldX = ScanPose.X + c * point.X - s * point.Y;
            var worldY = ScanPose.Y + s * point.X + c * point.Y;
            var screen = ToScreen(worldX, worldY, center, scale);
            graphics.DrawLine(scanPen, origin, screen);
        }
    }

    private void DrawRobot(Graphics graphics, PointF center, float scale)
    {
        var position = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var robotScale = GetBaseScale();
        var headingLength = 0.42f * robotScale;
        var headingEnd = new PointF(
            position.X + (float)Math.Cos(RobotPose.Theta) * headingLength,
            position.Y - (float)Math.Sin(RobotPose.Theta) * headingLength);

        using var bodyBrush = new SolidBrush(Color.FromArgb(98, 220, 140));
        using var haloPen = new Pen(Color.FromArgb(150, 98, 220, 140), 3);
        using var outlinePen = new Pen(Color.Black, 2);
        using var arrowCap = new AdjustableArrowCap(0.06f * robotScale, 0.08f * robotScale);
        using var headingPen = new Pen(Color.Red, 3) { CustomEndCap = arrowCap };
        using var labelBrush = new SolidBrush(Color.White);
        using var labelBackground = new SolidBrush(Color.FromArgb(220, 25, 34, 44));
        using var font = new Font("Segoe UI", 9, FontStyle.Bold);
        var bodyRadius = 0.16f * robotScale;
        var haloRadius = 0.26f * robotScale;
        var label = $"Robo: X {RobotPose.X:F2} m  Y {RobotPose.Y:F2} m";
        var labelSize = graphics.MeasureString(label, font);
        var labelX = Math.Clamp(position.X + haloRadius + 4, 0, Math.Max(0, ClientSize.Width - labelSize.Width - 8));
        var labelY = Math.Clamp(position.Y + haloRadius + 4, 0, Math.Max(0, ClientSize.Height - labelSize.Height - 4));
        graphics.DrawEllipse(haloPen, position.X - haloRadius, position.Y - haloRadius, haloRadius * 2, haloRadius * 2);
        graphics.FillEllipse(bodyBrush, position.X - bodyRadius, position.Y - bodyRadius, bodyRadius * 2, bodyRadius * 2);
        graphics.DrawLine(headingPen, position, headingEnd);
        graphics.DrawEllipse(outlinePen, position.X - bodyRadius, position.Y - bodyRadius, bodyRadius * 2, bodyRadius * 2);
        graphics.FillRectangle(labelBackground, labelX, labelY, labelSize.Width + 8, labelSize.Height + 4);
        graphics.DrawString(label, font, labelBrush, labelX + 4, labelY + 2);
    }

    private void DrawLegend(Graphics graphics)
    {
        using var background = new SolidBrush(Color.FromArgb(220, 25, 34, 44));
        using var wallBrush = new SolidBrush(Color.Black);
        using var temporaryBrush = new SolidBrush(TemporaryObstacleColor);
        using var historyBrush = new SolidBrush(LaserHistoryColor);
        using var scanBrush = new SolidBrush(Color.White);
        using var robotBrush = new SolidBrush(Color.FromArgb(98, 220, 140));
        using var textBrush = new SolidBrush(Color.FromArgb(218, 226, 234));
        using var font = new Font("Segoe UI", 9);

        var left = ClientSize.Width - 228;
        graphics.FillRoundedRectangle(background, new Rectangle(left, 16, 212, 126), 8);
        graphics.FillEllipse(wallBrush, left + 14, 31, 8, 8);
        graphics.DrawString("Paredes fixas", font, textBrush, left + 28, 27);
        graphics.FillEllipse(temporaryBrush, left + 14, 53, 8, 8);
        graphics.DrawString("Obstáculos temporários", font, textBrush, left + 28, 49);
        graphics.FillEllipse(historyBrush, left + 14, 75, 8, 8);
        graphics.DrawString("Feixes anteriores", font, textBrush, left + 28, 71);
        graphics.FillEllipse(scanBrush, left + 14, 97, 8, 8);
        graphics.DrawString("Feixes atuais", font, textBrush, left + 28, 93);
        graphics.FillEllipse(robotBrush, left + 14, 119, 8, 8);
        graphics.DrawString("Robo estimado", font, textBrush, left + 28, 115);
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

    private float GetBaseScale() =>
        Math.Min((ClientSize.Width - 60f) / 12f, (ClientSize.Height - 60f) / 10f);
}

internal static class GraphicsExtensions
{
    public static void FillRoundedRectangle(this Graphics graphics, Brush brush, Rectangle bounds, int radius)
    {
        using var path = new GraphicsPath();
        var diameter = radius * 2;
        path.AddArc(bounds.X, bounds.Y, diameter, diameter, 180, 90);
        path.AddArc(bounds.Right - diameter, bounds.Y, diameter, diameter, 270, 90);
        path.AddArc(bounds.Right - diameter, bounds.Bottom - diameter, diameter, diameter, 0, 90);
        path.AddArc(bounds.X, bounds.Bottom - diameter, diameter, diameter, 90, 90);
        path.CloseFigure();
        graphics.FillPath(brush, path);
    }
}
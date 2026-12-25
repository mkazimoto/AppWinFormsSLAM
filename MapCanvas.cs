using System.Drawing.Drawing2D;

namespace LidarSlamDemo;

internal sealed class MapCanvas : Control
{
    private static readonly Color BackgroundColor = Color.FromArgb(95, 105, 110);

    public MapCanvas()
    {
        DoubleBuffered = true;
        BackColor = BackgroundColor;
        Dock = DockStyle.Fill;
        MinimumSize = new Size(400, 300);
    }

    public IReadOnlyList<PointF> MapPoints { get; set; } = Array.Empty<PointF>();
    public IReadOnlyList<PointF> CurrentScan { get; set; } = Array.Empty<PointF>();
    public Pose2D RobotPose { get; set; }

    protected override void OnPaint(PaintEventArgs e)
    {
        base.OnPaint(e);
        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
        e.Graphics.Clear(BackgroundColor);

        var scale = Math.Min((ClientSize.Width - 60f) / 12f, (ClientSize.Height - 60f) / 10f);
        if (scale <= 0)
        {
            return;
        }

        var center = new PointF(ClientSize.Width / 2f, ClientSize.Height / 2f);
        DrawGrid(e.Graphics, center, scale);
        DrawScan(e.Graphics, center, scale);
        DrawMap(e.Graphics, center, scale);
        DrawRobot(e.Graphics, center, scale);
        DrawLegend(e.Graphics);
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

    private void DrawMap(Graphics graphics, PointF center, float scale)
    {
        using var pointBrush = new SolidBrush(Color.Black);
        var cellSize = Math.Max(3f, scale * 0.05f);
        foreach (var point in MapPoints)
        {
            var screen = ToScreen(point.X, point.Y, center, scale);
            graphics.FillRectangle(pointBrush, screen.X - cellSize / 2, screen.Y - cellSize / 2, cellSize, cellSize);
        }
    }

    private void DrawScan(Graphics graphics, PointF center, float scale)
    {
        using var scanPen = new Pen(Color.White, 1);
        var origin = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var c = Math.Cos(RobotPose.Theta);
        var s = Math.Sin(RobotPose.Theta);
        foreach (var point in CurrentScan)
        {
            var worldX = RobotPose.X + c * point.X - s * point.Y;
            var worldY = RobotPose.Y + s * point.X + c * point.Y;
            var screen = ToScreen(worldX, worldY, center, scale);
            graphics.DrawLine(scanPen, origin, screen);
        }
    }

    private void DrawRobot(Graphics graphics, PointF center, float scale)
    {
        var position = ToScreen(RobotPose.X, RobotPose.Y, center, scale);
        var headingEnd = ToScreen(
            RobotPose.X + Math.Cos(RobotPose.Theta) * 0.42,
            RobotPose.Y + Math.Sin(RobotPose.Theta) * 0.42,
            center,
            scale);

        using var bodyBrush = new SolidBrush(Color.FromArgb(98, 220, 140));
        using var haloPen = new Pen(Color.FromArgb(150, 98, 220, 140), 3);
        using var outlinePen = new Pen(Color.FromArgb(215, 255, 225), 2);
        using var headingPen = new Pen(Color.FromArgb(255, 255, 255), 3);
        using var labelBrush = new SolidBrush(Color.White);
        using var labelBackground = new SolidBrush(Color.FromArgb(220, 25, 34, 44));
        using var font = new Font("Segoe UI", 9, FontStyle.Bold);
        var label = $"Robo: X {RobotPose.X:F2} m  Y {RobotPose.Y:F2} m";
        var labelSize = graphics.MeasureString(label, font);
        var labelX = Math.Clamp(position.X + 15, 0, Math.Max(0, ClientSize.Width - labelSize.Width - 8));
        var labelY = Math.Clamp(position.Y + 15, 0, Math.Max(0, ClientSize.Height - labelSize.Height - 4));
        graphics.DrawEllipse(haloPen, position.X - 13, position.Y - 13, 26, 26);
        graphics.FillEllipse(bodyBrush, position.X - 8, position.Y - 8, 16, 16);
        graphics.DrawEllipse(outlinePen, position.X - 8, position.Y - 8, 16, 16);
        graphics.DrawLine(headingPen, position, headingEnd);
        graphics.FillRectangle(labelBackground, labelX, labelY, labelSize.Width + 8, labelSize.Height + 4);
        graphics.DrawString(label, font, labelBrush, labelX + 4, labelY + 2);
    }

    private void DrawLegend(Graphics graphics)
    {
        using var background = new SolidBrush(Color.FromArgb(220, 25, 34, 44));
        using var mapBrush = new SolidBrush(Color.Black);
        using var scanBrush = new SolidBrush(Color.White);
        using var robotBrush = new SolidBrush(Color.FromArgb(98, 220, 140));
        using var textBrush = new SolidBrush(Color.FromArgb(218, 226, 234));
        using var font = new Font("Segoe UI", 9);

        graphics.FillRoundedRectangle(background, new Rectangle(ClientSize.Width - 188, 16, 172, 82), 8);
        graphics.FillEllipse(mapBrush, ClientSize.Width - 174, 31, 8, 8);
        graphics.DrawString("Paredes mapeadas", font, textBrush, ClientSize.Width - 160, 27);
        graphics.FillEllipse(scanBrush, ClientSize.Width - 174, 53, 8, 8);
        graphics.DrawString("Feixes LIDAR", font, textBrush, ClientSize.Width - 160, 49);
        graphics.FillEllipse(robotBrush, ClientSize.Width - 174, 75, 8, 8);
        graphics.DrawString("Robo estimado", font, textBrush, ClientSize.Width - 160, 71);
    }

    private static PointF ToScreen(double x, double y, PointF center, float scale) =>
        new(center.X + (float)x * scale, center.Y - (float)y * scale);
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
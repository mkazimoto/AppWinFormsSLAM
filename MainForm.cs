namespace LidarSlamDemo;

internal sealed class MainForm : Form
{
    private readonly SlamSimulator _simulator = new();
    private readonly MapCanvas _mapCanvas = new();
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 120 };
    private readonly Button _runButton = new();
    private readonly Label _poseLabel = new();
    private readonly Label _scanLabel = new();
    private readonly Label _qualityLabel = new();

    public MainForm()
    {
        Text = "LDS-01RR | Mapeamento SLAM 2D";
        StartPosition = FormStartPosition.CenterScreen;
        MinimumSize = new Size(900, 620);
        Size = new Size(1200, 800);
        BackColor = Color.FromArgb(24, 32, 42);
        ForeColor = Color.FromArgb(226, 234, 242);
        Font = new Font("Segoe UI", 9);

        var toolbar = CreateToolbar();
        Controls.Add(_mapCanvas);
        Controls.Add(CreateStatusBar());
        Controls.Add(toolbar);

        _timer.Tick += (_, _) => AdvanceSimulation();
        _mapCanvas.MapPoints = _simulator.MapPoints;
        _mapCanvas.CurrentScan = _simulator.CurrentScan;
        _mapCanvas.RobotPose = _simulator.EstimatedPose;
        UpdateStatus();
    }

    protected override void OnFormClosed(FormClosedEventArgs e)
    {
        _timer.Stop();
        _timer.Dispose();
        base.OnFormClosed(e);
    }

    private Control CreateToolbar()
    {
        var toolbar = new FlowLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 58,
            Padding = new Padding(12, 9, 12, 7),
            BackColor = Color.FromArgb(31, 41, 53),
            WrapContents = false
        };

        _runButton.Text = "Iniciar";
        _runButton.Width = 100;
        _runButton.Height = 34;
        _runButton.FlatStyle = FlatStyle.Flat;
        _runButton.BackColor = Color.FromArgb(54, 132, 102);
        _runButton.ForeColor = Color.White;
        _runButton.FlatAppearance.BorderSize = 0;
        _runButton.Click += (_, _) => ToggleSimulation();

        var resetButton = new Button
        {
            Text = "Reiniciar",
            Width = 100,
            Height = 34,
            FlatStyle = FlatStyle.Flat,
            BackColor = Color.FromArgb(52, 65, 80),
            ForeColor = Color.White,
            FlatAppearance = { BorderSize = 0 }
        };
        resetButton.Click += (_, _) => ResetSimulation();

        var title = new Label
        {
            Text = "DEMO SLAM 2D",
            AutoSize = true,
            ForeColor = Color.FromArgb(158, 185, 207),
            Font = new Font("Segoe UI Semibold", 10),
            Margin = new Padding(20, 9, 4, 0)
        };
        var sensorInfo = new Label
        {
            Text = "Mapa em construcao • varreduras LIDAR sinteticas",
            AutoSize = true,
            ForeColor = Color.FromArgb(136, 153, 169),
            Margin = new Padding(4, 10, 0, 0)
        };

        toolbar.Controls.Add(_runButton);
        toolbar.Controls.Add(resetButton);
        toolbar.Controls.Add(title);
        toolbar.Controls.Add(sensorInfo);
        return toolbar;
    }

    private Control CreateStatusBar()
    {
        var statusBar = new TableLayoutPanel
        {
            Dock = DockStyle.Bottom,
            Height = 42,
            ColumnCount = 3,
            RowCount = 1,
            Padding = new Padding(14, 0, 10, 0),
            BackColor = Color.FromArgb(31, 41, 53)
        };
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 48));
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 25));
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 27));

        ConfigureStatusLabel(_poseLabel);
        ConfigureStatusLabel(_scanLabel);
        ConfigureStatusLabel(_qualityLabel);
        statusBar.Controls.Add(_poseLabel, 0, 0);
        statusBar.Controls.Add(_scanLabel, 1, 0);
        statusBar.Controls.Add(_qualityLabel, 2, 0);
        return statusBar;
    }

    private static void ConfigureStatusLabel(Label label)
    {
        label.Dock = DockStyle.Fill;
        label.TextAlign = ContentAlignment.MiddleLeft;
        label.ForeColor = Color.FromArgb(197, 210, 222);
        label.AutoEllipsis = true;
    }

    private void ToggleSimulation()
    {
        if (_timer.Enabled)
        {
            _timer.Stop();
            _runButton.Text = "Continuar";
            _runButton.BackColor = Color.FromArgb(54, 132, 102);
        }
        else
        {
            _timer.Start();
            _runButton.Text = "Pausar";
            _runButton.BackColor = Color.FromArgb(165, 111, 53);
        }
    }

    private void ResetSimulation()
    {
        _timer.Stop();
        _runButton.Text = "Iniciar";
        _runButton.BackColor = Color.FromArgb(54, 132, 102);
        _simulator.Reset();
        RefreshView();
    }

    private void AdvanceSimulation()
    {
        _simulator.Step();
        RefreshView();
    }

    private void RefreshView()
    {
        _mapCanvas.MapPoints = _simulator.MapPoints;
        _mapCanvas.CurrentScan = _simulator.CurrentScan;
        _mapCanvas.RobotPose = _simulator.EstimatedPose;
        _mapCanvas.Invalidate();
        UpdateStatus();
    }

    private void UpdateStatus()
    {
        var pose = _simulator.EstimatedPose;
        _poseLabel.Text = $"Pose estimada: X {pose.X,5:F2} m   Y {pose.Y,5:F2} m   θ {pose.Theta * 180 / Math.PI,5:F1}°";
        _scanLabel.Text = $"Varreduras: {_simulator.ScanCount}   •   Mapa: {_simulator.MapPoints.Count:N0} pontos";
        _qualityLabel.Text = double.IsNaN(_simulator.LastMatchError)
            ? "Localizacao indisponivel: varredura vazia"
            : $"Erro de correspondencia: {_simulator.LastMatchError:F3} m²";
    }
}

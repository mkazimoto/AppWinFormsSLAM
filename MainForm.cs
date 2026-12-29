using System.Diagnostics;
using System.Globalization;
using System.Text.Json;

namespace LidarSlamDemo;

internal sealed class MainForm : Form
{
    private const string DefaultBaudRate = "115200";
    private static readonly string[] SupportedBaudRates = [DefaultBaudRate, "230400", "460800", "921600"];
    private readonly SlamSimulator _simulator = new();
    private readonly MapStorage _storage;
    private readonly SerialSettingsStorage _serialSettingsStorage;
    private readonly BeamSettingsStorage _beamSettingsStorage;
    private readonly AutonomousNavigator _navigator = new();
    private readonly MapCanvas _mapCanvas = new();
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 120 };
    private readonly System.Windows.Forms.Timer _animationTimer = new() { Interval = 16 };
    private readonly Stopwatch _animationClock = new();
    private readonly Button _runButton = new();
    private readonly Button _resetButton = new();
    private readonly Button _cleanupButton = new();
    private readonly Button _usbButton = new();
    private readonly Button _navigateButton = new();
    private readonly List<Button> _commandButtons = [];
    private readonly ComboBox _mapSelector = new();
    private readonly ComboBox _portSelector = new();
    private readonly ComboBox _baudSelector = new();
    private readonly ComboBox _beamSelector = new();
    private readonly BufferedStatusLabel _poseLabel = new();
    private readonly BufferedStatusLabel _scanLabel = new();
    private readonly BufferedStatusLabel _qualityLabel = new();
    private readonly BufferedStatusLabel _inputStatusLabel = new();
    private Esp32LidarSerialReceiver? _serialReceiver;
    private IReadOnlyList<PointF>? _latestScan;
    private IReadOnlyList<PointF> _plannedPath = Array.Empty<PointF>();
    private bool _processingScans;
    private Pose2D _animationStart;
    private Pose2D _animationTarget;
    private bool _completionPending;
    private bool _navigationCompletionPending;
    private bool _cleanupCompletionPending;
    private bool _changingMapSelection;
    private bool _changingBeamSelection;
    private int _beamCount = LidarBeamSettings.Default;
    private int _usbMappingVersion;
    private SerialSettings? _serialSettings;

    public MainForm()
        : this(new MapStorage(), new SerialSettingsStorage(), new BeamSettingsStorage())
    {
    }

    internal MainForm(MapStorage storage)
        : this(storage, new SerialSettingsStorage(), new BeamSettingsStorage())
    {
    }

    internal MainForm(MapStorage storage, SerialSettingsStorage serialSettingsStorage,
        BeamSettingsStorage? beamSettingsStorage = null)
    {
        _storage = storage;
        _serialSettingsStorage = serialSettingsStorage;
        _beamSettingsStorage = beamSettingsStorage ?? new BeamSettingsStorage();
        _serialSettings = _serialSettingsStorage.Load();
        _beamCount = _beamSettingsStorage.Load()?.BeamCount ?? LidarBeamSettings.Default;
        _simulator.SetBeamCount(_beamCount);
        _simulator.Reset();
        Text = "SLAM 2D - Mapeamento e Localização Simultâneos - WinForms";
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
        _animationTimer.Tick += (_, _) => UpdateAnimation();
        RefreshView();
        Shown += (_, _) => LoadInitialMap();
    }

    protected override void OnFormClosed(FormClosedEventArgs e)
    {
        _timer.Stop();
        _timer.Dispose();
        _animationTimer.Stop();
        _animationTimer.Dispose();
        _serialReceiver?.Dispose();
        base.OnFormClosed(e);
    }

    private Control CreateToolbar()
    {
        var toolbar = new TableLayoutPanel
        {
            Dock = DockStyle.Top,
            Height = 214,
            Padding = new Padding(12, 6, 12, 6),
            BackColor = Color.FromArgb(31, 41, 53),
            ColumnCount = 1,
            RowCount = 2
        };
        toolbar.RowStyles.Add(new RowStyle(SizeType.Absolute, 28));
        toolbar.RowStyles.Add(new RowStyle(SizeType.Percent, 100));

        _runButton.Text = "Iniciar";
        _runButton.Width = 100;
        _runButton.Height = 34;
        _runButton.FlatStyle = FlatStyle.Flat;
        _runButton.BackColor = Color.FromArgb(54, 132, 102);
        _runButton.ForeColor = Color.White;
        _runButton.FlatAppearance.BorderSize = 0;
        _runButton.Click += (_, _) => ToggleSimulation();

        _resetButton.Text = "Reiniciar";
        _resetButton.Width = 100;
        _resetButton.Height = 34;
        _resetButton.FlatStyle = FlatStyle.Flat;
        _resetButton.BackColor = Color.FromArgb(52, 65, 80);
        _resetButton.ForeColor = Color.White;
        _resetButton.FlatAppearance.BorderSize = 0;
        _resetButton.Click += (_, _) => ResetSimulation();

        _cleanupButton.Text = "Limpeza";
        _cleanupButton.Width = 100;
        _cleanupButton.Height = 34;
        _cleanupButton.FlatStyle = FlatStyle.Flat;
        _cleanupButton.BackColor = Color.FromArgb(52, 85, 119);
        _cleanupButton.ForeColor = Color.White;
        _cleanupButton.FlatAppearance.BorderSize = 0;
        _cleanupButton.Enabled = false;
        _cleanupButton.Click += (_, _) => ToggleCleanup();

        var zoomLabel = new Label
        {
            Text = "Zoom:",
            AutoSize = true,
            Margin = new Padding(10, 10, 2, 0)
        };
        var zoomOutButton = new Button
        {
            Text = "-",
            Width = 38,
            Height = 34,
            FlatStyle = FlatStyle.Flat,
            BackColor = Color.FromArgb(52, 65, 80),
            ForeColor = Color.White,
            AccessibleName = "Diminuir zoom",
            Margin = new Padding(0, 0, 2, 0)
        };
        zoomOutButton.FlatAppearance.BorderSize = 0;
        zoomOutButton.Click += (_, _) => _mapCanvas.ZoomOut();

        var zoomInButton = new Button
        {
            Text = "+",
            Width = 38,
            Height = 34,
            FlatStyle = FlatStyle.Flat,
            BackColor = Color.FromArgb(52, 65, 80),
            ForeColor = Color.White,
            AccessibleName = "Aumentar zoom",
            Margin = new Padding(0)
        };
        zoomInButton.FlatAppearance.BorderSize = 0;
        zoomInButton.Click += (_, _) => _mapCanvas.ZoomIn();

        var resetButton = _resetButton;

        var title = new Label
        {
            Text = "SLAM 2D - Mapeamento e Localização Simultâneos - WinForms",
            AutoSize = true,
            ForeColor = Color.FromArgb(158, 185, 207),
            Font = new Font("Segoe UI Semibold", 10),
            Margin = new Padding(20, 9, 4, 0)
        };
        var sensorInfo = new Label
        {
            Text = "LIDAR sintetico",
            AutoSize = true,
            ForeColor = Color.FromArgb(136, 153, 169),
            Margin = new Padding(12, 10, 0, 0)
        };
        var beamLabel = new Label
        {
            Text = "Feixes:",
            AutoSize = true,
            Margin = new Padding(16, 10, 2, 0)
        };
        _beamSelector.DropDownStyle = ComboBoxStyle.DropDownList;
        _beamSelector.Width = 70;
        _beamSelector.Margin = new Padding(0, 2, 0, 0);
        foreach (var beamCount in LidarBeamSettings.SupportedCounts)
        {
            _beamSelector.Items.Add(beamCount);
        }

        _beamSelector.SelectedItem = _beamCount;
        _beamSelector.SelectedIndexChanged += (_, _) => ChangeBeamCount();

        var mapLabel = new Label
        {
            Text = "Mapa:",
            AutoSize = true,
            Margin = new Padding(14, 10, 2, 0)
        };
        _mapSelector.DropDownStyle = ComboBoxStyle.DropDownList;
        _mapSelector.Width = 175;
        _mapSelector.Margin = new Padding(0, 5, 0, 0);
        _mapSelector.Items.AddRange([
            new MapOption("Dois cômodos", SimulatedMap.TwoRooms),
            new MapOption("Sala aberta", SimulatedMap.OpenRoom),
            new MapOption("Sala com ilha", SimulatedMap.IslandRoom),
            new MapOption("Corredor central", SimulatedMap.CorridorRooms),
            new MapOption("Labirinto", SimulatedMap.Maze)
        ]);
        _mapSelector.SelectedIndex = 0;
        _mapSelector.SelectedIndexChanged += (_, _) => ChangeMap();

        var portLabel = new Label
        {
            Text = "USB/COM:",
            AutoSize = true,
            Margin = new Padding(14, 10, 2, 0)
        };
        _portSelector.DropDownStyle = ComboBoxStyle.DropDownList;
        _portSelector.Width = 90;
        _portSelector.Margin = new Padding(0, 5, 0, 0);
        _portSelector.DropDown += (_, _) => RefreshSerialPorts();
        RefreshSerialPorts();

        var baudLabel = new Label
        {
            Text = "Baud:",
            AutoSize = true,
            Margin = new Padding(8, 10, 2, 0)
        };
        _baudSelector.DropDownStyle = ComboBoxStyle.DropDownList;
        _baudSelector.Width = 90;
        _baudSelector.Items.AddRange(SupportedBaudRates);
        var preferredBaudRate = _serialSettings?.BaudRate.ToString(CultureInfo.InvariantCulture);
        _baudSelector.SelectedItem = preferredBaudRate is not null &&
            _baudSelector.Items.Contains(preferredBaudRate)
            ? preferredBaudRate
            : DefaultBaudRate;
        _baudSelector.Margin = new Padding(0, 5, 0, 0);

        _usbButton.Text = "Conectar ESP32 via USB";
        _usbButton.Width = 140;
        _usbButton.Height = 34;
        _usbButton.FlatStyle = FlatStyle.Flat;
        _usbButton.BackColor = Color.FromArgb(52, 85, 119);
        _usbButton.ForeColor = Color.White;
        _usbButton.FlatAppearance.BorderSize = 0;
        _usbButton.Click += (_, _) => ToggleUsbConnection();

        _navigateButton.Text = "Navegação autônoma";
        _navigateButton.Width = 150;
        _navigateButton.Height = 34;
        _navigateButton.FlatStyle = FlatStyle.Flat;
        _navigateButton.BackColor = Color.FromArgb(52, 85, 119);
        _navigateButton.ForeColor = Color.White;
        _navigateButton.FlatAppearance.BorderSize = 0;
        _navigateButton.Enabled = false;
        _navigateButton.Click += (_, _) => ToggleNavigation();

        var header = new FlowLayoutPanel
        {
            Dock = DockStyle.Fill,
            WrapContents = false,
            BackColor = toolbar.BackColor,
            Margin = new Padding(0)
        };
        header.Controls.Add(title);
        header.Controls.Add(sensorInfo);
        header.Controls.Add(beamLabel);
        header.Controls.Add(_beamSelector);

        var simulationGroup = CreateControlGroup("Simulação");
        var simulationControls = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 2,
            BackColor = simulationGroup.BackColor,
            Padding = new Padding(2, 0, 2, 0)
        };
        simulationControls.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
        simulationControls.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
        var simulationActions = CreateControlRow();
        simulationActions.Controls.Add(_runButton);
        simulationActions.Controls.Add(resetButton);
        simulationActions.Controls.Add(_cleanupButton);
        simulationActions.Controls.Add(zoomLabel);
        simulationActions.Controls.Add(zoomOutButton);
        simulationActions.Controls.Add(zoomInButton);
        var mapControls = CreateControlRow();
        mapControls.Controls.Add(mapLabel);
        mapControls.Controls.Add(_mapSelector);
        simulationControls.Controls.Add(simulationActions, 0, 0);
        simulationControls.Controls.Add(mapControls, 0, 1);
        simulationGroup.Controls.Add(simulationControls);

        var esp32Group = CreateControlGroup("ESP32 - Lidar LDS01RR");
        var esp32Controls = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 1,
            RowCount = 3,
            BackColor = esp32Group.BackColor,
            Padding = new Padding(2, 0, 2, 0)
        };
        esp32Controls.RowStyles.Add(new RowStyle(SizeType.Percent, 33.34f));
        esp32Controls.RowStyles.Add(new RowStyle(SizeType.Percent, 33.33f));
        esp32Controls.RowStyles.Add(new RowStyle(SizeType.Percent, 33.33f));
        var serialSettings = CreateControlRow();
        serialSettings.Controls.Add(portLabel);
        serialSettings.Controls.Add(_portSelector);
        serialSettings.Controls.Add(baudLabel);
        serialSettings.Controls.Add(_baudSelector);
        var serialActions = CreateControlRow();
        serialActions.Controls.Add(_usbButton);
        serialActions.Controls.Add(_navigateButton);
        var commandActions = CreateControlRow();
        commandActions.Controls.Add(CreateCommandButton(RobotCommand.Forward, "Frente", 60));
        commandActions.Controls.Add(CreateCommandButton(RobotCommand.TurnLeft, "Girar para Esquerda", 125));
        commandActions.Controls.Add(CreateCommandButton(RobotCommand.TurnRight, "Girar para Direita", 115));
        commandActions.Controls.Add(CreateCommandButton(RobotCommand.Back, "Voltar", 60));
        esp32Controls.Controls.Add(serialSettings, 0, 0);
        esp32Controls.Controls.Add(serialActions, 0, 1);
        esp32Controls.Controls.Add(commandActions, 0, 2);
        esp32Group.Controls.Add(esp32Controls);

        var groups = new TableLayoutPanel
        {
            Dock = DockStyle.Fill,
            ColumnCount = 2,
            RowCount = 1,
            BackColor = toolbar.BackColor,
            Margin = new Padding(0)
        };
        groups.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 55));
        groups.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 45));
        groups.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
        groups.Controls.Add(simulationGroup, 0, 0);
        groups.Controls.Add(esp32Group, 1, 0);

        toolbar.Controls.Add(header, 0, 0);
        toolbar.Controls.Add(groups, 0, 1);
        return toolbar;
    }

    private static GroupBox CreateControlGroup(string text) =>
        new()
        {
            Text = text,
            Dock = DockStyle.Fill,
            ForeColor = Color.FromArgb(197, 210, 222),
            BackColor = Color.FromArgb(31, 41, 53),
            Margin = new Padding(4, 0, 4, 0),
            Padding = new Padding(6)
        };

    private static FlowLayoutPanel CreateControlRow() =>
        new()
        {
            Dock = DockStyle.Fill,
            FlowDirection = FlowDirection.LeftToRight,
            WrapContents = false,
            BackColor = Color.FromArgb(31, 41, 53),
            Margin = new Padding(0)
        };

    private Button CreateCommandButton(RobotCommand command, string text, int width)
    {
        var button = new Button
        {
            Text = text,
            Width = width,
            Height = 34,
            FlatStyle = FlatStyle.Flat,
            BackColor = Color.FromArgb(52, 65, 80),
            ForeColor = Color.White,
            Enabled = false,
            AccessibleName = text
        };
        button.FlatAppearance.BorderSize = 0;
        button.Click += (_, _) => SendManualCommand(command);
        _commandButtons.Add(button);
        return button;
    }

    private Control CreateStatusBar()
    {
        var statusBar = new BufferedStatusBar
        {
            Dock = DockStyle.Bottom,
            Height = 42,
            ColumnCount = 4,
            RowCount = 1,
            Padding = new Padding(14, 0, 10, 0),
            BackColor = Color.FromArgb(31, 41, 53)
        };
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 35));
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 22));
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 23));
        statusBar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 20));

        ConfigureStatusLabel(_poseLabel);
        ConfigureStatusLabel(_scanLabel);
        ConfigureStatusLabel(_qualityLabel);
        ConfigureStatusLabel(_inputStatusLabel);
        statusBar.Controls.Add(_poseLabel, 0, 0);
        statusBar.Controls.Add(_scanLabel, 1, 0);
        statusBar.Controls.Add(_qualityLabel, 2, 0);
        statusBar.Controls.Add(_inputStatusLabel, 3, 0);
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
        if (_serialReceiver is not null)
        {
            return;
        }

        if (_animationTimer.Enabled)
        {
            _timer.Stop();
            _animationTimer.Stop();
            UpdateAnimation();
            if (!_runButton.Enabled)
            {
                return;
            }

            // The completion dialog has already reset the button; do not offer to continue afterwards.
            if (_simulator.IsComplete && !_simulator.IsNavigating && !_simulator.IsCleaning &&
                !_completionPending && !_navigationCompletionPending && !_cleanupCompletionPending)
            {
                return;
            }

            _animationClock.Stop();
            _runButton.Text = "Continuar";
            _runButton.BackColor = Color.FromArgb(54, 132, 102);
        }
        else
        {
            if (_simulator.IsComplete && !_simulator.IsNavigating && !_simulator.IsCleaning &&
                !_completionPending && !_navigationCompletionPending && !_cleanupCompletionPending)
            {
                _simulator.StartNavigation();
                _inputStatusLabel.Text = "Simulação: navegando pelo mapa salvo";
            }

            if (_animationStart != _animationTarget && _animationClock.Elapsed.TotalMilliseconds < _timer.Interval)
            {
                _animationClock.Start();
            }

            if (!_completionPending && !_navigationCompletionPending)
            {
                _timer.Start();
            }

            _animationTimer.Start();
            _runButton.Text = "Pausar";
            _runButton.BackColor = Color.FromArgb(165, 111, 53);
        }
    }

    private void ToggleCleanup()
    {
        if (_serialReceiver is not null)
        {
            return;
        }

        if (_simulator.IsCleaning)
        {
            _simulator.StopCleanup();
            _timer.Stop();
            _animationTimer.Stop();
            _animationClock.Reset();
            _cleanupCompletionPending = false;
            _runButton.Enabled = true;
            _runButton.Text = "Iniciar";
            _runButton.BackColor = Color.FromArgb(54, 132, 102);
            _inputStatusLabel.Text = "Simulação: limpeza interrompida";
            UpdateCleanupButton();
            _mapCanvas.Invalidate();
            return;
        }

        if (!_simulator.IsComplete || _simulator.IsNavigating)
        {
            return;
        }

        var plan = CoveragePathPlanner.Plan(
            _simulator.WallPoints, _simulator.TemporaryPoints, _simulator.LaserCells, _simulator.EstimatedPose);
        if (plan.Path.Count < 2)
        {
            MessageBox.Show(this, "Não foi possível planejar a limpeza: não há área livre alcançável no mapa.",
                "Limpeza", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        _plannedPath = plan.Path;
        _simulator.StartCleanup(_plannedPath);
        RefreshView();
        _timer.Start();
        _animationTimer.Start();
        _runButton.Text = "Pausar";
        _runButton.BackColor = Color.FromArgb(165, 111, 53);
        _inputStatusLabel.Text = "Simulação: limpeza pelo caminho planejado";
        UpdateCleanupButton();
    }

    private void UpdateCleanupButton()
    {
        var cleaning = _simulator.IsCleaning;
        _cleanupButton.Text = cleaning ? "Parar limpeza" : "Limpeza";
        _cleanupButton.BackColor = cleaning
            ? Color.FromArgb(165, 111, 53)
            : Color.FromArgb(52, 85, 119);
        _cleanupButton.Enabled = _serialReceiver is null &&
            (cleaning || (_simulator.IsComplete && !_simulator.IsNavigating));
    }

    private void ResetSimulation()
    {
        if (_serialReceiver is not null)
        {
            return;
        }

        StopSimulation();
        try
        {
            _storage.Delete(_simulator.CurrentMap);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            RefreshView();
            if (_simulator.IsComplete)
            {
                SetSavedMapState();
            }

            ShowStorageError("Não foi possível apagar o mapa salvo. O mapa atual foi mantido.", ex);
            return;
        }

        _simulator.Reset();
        _plannedPath = Array.Empty<PointF>();
        RefreshView();
    }

    private void ChangeMap()
    {
        if (_serialReceiver is not null || _changingMapSelection || _mapSelector.SelectedItem is not MapOption option ||
            option.Map == _simulator.CurrentMap)
        {
            return;
        }

        SavedMap? saved;
        try
        {
            saved = _storage.Load(option.Map);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            StopSimulation();
            _changingMapSelection = true;
            _mapSelector.SelectedItem = _mapSelector.Items.Cast<MapOption>()
                .First(item => item.Map == _simulator.CurrentMap);
            _changingMapSelection = false;
            RefreshView();
            if (_simulator.IsComplete)
            {
                SetSavedMapState();
            }

            ShowStorageError("Não foi possível carregar o mapa salvo. O ambiente anterior foi mantido.", ex);
            return;
        }

        StopSimulation();
        _plannedPath = Array.Empty<PointF>();
        _simulator.LoadMap(option.Map);
        if (saved is not null)
        {
            _simulator.RestoreMap(saved);
            SetSavedMapState();
        }

        RefreshView();
    }

    private void ChangeBeamCount()
    {
        if (_changingBeamSelection || _beamSelector.SelectedItem is not int beamCount || beamCount == _beamCount)
        {
            return;
        }

        var previousBeamCount = _beamCount;
        if (_serialReceiver is { } receiver)
        {
            receiver.BeamCount = beamCount;
            _navigator.Stop();
            Interlocked.Exchange(ref _latestScan, null);
            _usbMappingVersion++;
            _beamCount = beamCount;
            _plannedPath = Array.Empty<PointF>();
            _simulator.SetBeamCount(beamCount);
            _simulator.BeginExternalMapping();
            ResetNavigationControls();
            _inputStatusLabel.Text = $"USB: {beamCount} feixes; aguardando varredura";
            RefreshView();
            SaveBeamSettings(beamCount);
            return;
        }

        SavedMap? saved;
        try
        {
            saved = _storage.Load(_simulator.CurrentMap);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            _changingBeamSelection = true;
            _beamSelector.SelectedItem = previousBeamCount;
            _changingBeamSelection = false;
            ShowStorageError("Não foi possível carregar o mapa salvo. O número de feixes anterior foi mantido.", ex);
            return;
        }

        StopSimulation();
        _plannedPath = Array.Empty<PointF>();
        _beamCount = beamCount;
        _simulator.SetBeamCount(beamCount);
        _simulator.Reset();
        if (saved is not null)
        {
            _simulator.RestoreMap(saved);
            SetSavedMapState();
        }

        RefreshView();
        SaveBeamSettings(beamCount);
    }

    private void SaveBeamSettings(int beamCount)
    {
        try
        {
            _beamSettingsStorage.Save(new BeamSettings(beamCount));
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidDataException)
        {
            MessageBox.Show(this, $"Feixes alterados, mas não foi possível salvar a preferência.\n\n{ex.Message}",
                "Configuração", MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }
    }

    private void LoadInitialMap()
    {
        SavedMap? saved;
        try
        {
            saved = _storage.Load(_simulator.CurrentMap);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            ShowStorageError("Não foi possível carregar o mapa salvo.", ex);
            return;
        }

        if (saved is not null)
        {
            _simulator.RestoreMap(saved);
            SetSavedMapState();
            RefreshView();
        }
    }

    private void StopSimulation()
    {
        _timer.Stop();
        _animationTimer.Stop();
        _animationClock.Reset();
        _simulator.StopCleanup();
        _completionPending = false;
        _navigationCompletionPending = false;
        _cleanupCompletionPending = false;
        _runButton.Enabled = true;
        _runButton.Text = "Iniciar";
        _runButton.BackColor = Color.FromArgb(54, 132, 102);
        _inputStatusLabel.Text = "Fonte: simulador";
        UpdateCleanupButton();
    }

    private void AdvanceSimulation()
    {
        var navigating = _simulator.IsNavigating;
        var cleaning = _simulator.IsCleaning;
        if (cleaning)
        {
            _simulator.StepCleanup();
        }
        else if (navigating)
        {
            _simulator.StepNavigation();
        }
        else
        {
            _simulator.Step();
        }

        _animationStart = _mapCanvas.RobotPose;
        _animationTarget = _simulator.EstimatedPose;
        _animationClock.Reset();
        if (cleaning)
        {
            if (_simulator.IsCleaningComplete)
            {
                _timer.Stop();
                _cleanupCompletionPending = true;
            }
        }
        else if (navigating)
        {
            if (_simulator.IsNavigationComplete)
            {
                _timer.Stop();
                _navigationCompletionPending = true;
            }
        }
        else if (_simulator.IsComplete)
        {
            _timer.Stop();
            _completionPending = true;
        }

        RefreshView(animate: true);
        if (_completionPending)
        {
            try
            {
                _storage.Save(_simulator.CreateSavedMap());
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
            {
                var animationWasRunning = _animationTimer.Enabled;
                _animationTimer.Stop();
                ShowStorageError("Mapeamento concluído, mas não foi possível salvar o mapa.", ex);
                if (animationWasRunning)
                {
                    _animationTimer.Start();
                }
            }
        }

        _animationClock.Start();
    }

    private void RefreshView(bool animate = false, bool keepLaserHistory = false)
    {
        _mapCanvas.WallPoints = _simulator.WallPoints;
        _mapCanvas.WallRevision = _simulator.WallRevision;
        _mapCanvas.TemporaryPoints = _simulator.TemporaryPoints;
        _mapCanvas.LaserCells = _simulator.LaserCells;
        _mapCanvas.PlannedPath = _plannedPath;
        _mapCanvas.PlannedPathTraversedPoints = _simulator.CleanupTraversedPoints;
        // Beams from an unknown pose would be drawn rotated over the map.
        _mapCanvas.CurrentScan = _simulator.IsLocalizationLost ? Array.Empty<PointF>() : _simulator.CurrentScan;
        _mapCanvas.ScanPose = _simulator.EstimatedPose;
        if (!animate)
        {
            // Redrawing every past beam on each USB scan gets slower as the map grows.
            if (!keepLaserHistory)
            {
                _mapCanvas.ResetLaserHistory();
            }

            _animationStart = _simulator.EstimatedPose;
            _animationTarget = _simulator.EstimatedPose;
            _mapCanvas.RobotPose = _simulator.EstimatedPose;
        }

        _mapCanvas.Invalidate();
        UpdateStatus();
        UpdateCleanupButton();
    }

    private void UpdateAnimation()
    {
        if (!_animationClock.IsRunning)
        {
            return;
        }

        var progress = Math.Min(1, _animationClock.Elapsed.TotalMilliseconds / _timer.Interval);
        _mapCanvas.RobotPose = InterpolatePose(_animationStart, _animationTarget, progress);
        if (progress >= 1)
        {
            _animationClock.Stop();
        }

        _mapCanvas.Invalidate();
        UpdatePoseLabel();
        if (progress >= 1 && _completionPending)
        {
            _animationTimer.Stop();
            _completionPending = false;
            SetSavedMapState();
            MessageBox.Show(this, "Mapeamento concluído.", "SLAM", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        else if (progress >= 1 && _navigationCompletionPending)
        {
            _animationTimer.Stop();
            _navigationCompletionPending = false;
            _inputStatusLabel.Text = "Simulação: robô de volta ao ponto de origem";
            SetSavedMapState();
            MessageBox.Show(this, "Navegação concluída: robô de volta ao ponto de origem.", "SLAM",
                MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        else if (progress >= 1 && _cleanupCompletionPending)
        {
            _animationTimer.Stop();
            _cleanupCompletionPending = false;
            _inputStatusLabel.Text = "Simulação: limpeza concluída";
            SetSavedMapState();
            MessageBox.Show(this, "Limpeza concluída: robô de volta ao ponto de origem.", "SLAM",
                MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
    }

    private void SetSavedMapState()
    {
        _runButton.Enabled = true;
        _runButton.Text = "Iniciar";
        _runButton.BackColor = Color.FromArgb(54, 132, 102);
        UpdateCleanupButton();
    }

    private void ShowStorageError(string message, Exception ex) =>
        MessageBox.Show(this, $"{message}\n\n{ex.Message}", "SLAM", MessageBoxButtons.OK, MessageBoxIcon.Error);

    internal static Pose2D InterpolatePose(Pose2D start, Pose2D target, double progress)
    {
        progress = Math.Clamp(progress, 0, 1);
        if (progress == 1)
        {
            return target;
        }

        var angleDifference = Math.Atan2(
            Math.Sin(target.Theta - start.Theta),
            Math.Cos(target.Theta - start.Theta));
        var angle = start.Theta + angleDifference * progress;
        return new Pose2D(
            start.X + (target.X - start.X) * progress,
            start.Y + (target.Y - start.Y) * progress,
            Math.Atan2(Math.Sin(angle), Math.Cos(angle)));
    }

    private void UpdateStatus()
    {
        UpdatePoseLabel();
        var scanText = $"Varreduras: {_simulator.ScanCount}   •   Mapa: {_simulator.MapPoints.Count:N0} pontos";
        if (_scanLabel.Text != scanText)
        {
            _scanLabel.Text = scanText;
        }

        var qualityText = _simulator.IsAwaitingInitialAlignment
            ? "Aguardando canto de 90°"
            : _simulator.IsLocalizationLost
            ? "Localização perdida: mapa preservado"
            : _serialReceiver is not null
            ? "Sem odometria"
            : double.IsNaN(_simulator.LastMatchError)
            ? "Localizacao indisponivel: varredura vazia"
            : $"Erro de correspondencia: {_simulator.LastMatchError:F3} m²";
        if (_qualityLabel.Text != qualityText)
        {
            _qualityLabel.Text = qualityText;
        }
    }

    private void RefreshSerialPorts()
    {
        var selectedPort = _portSelector.SelectedItem as string ?? _serialSettings?.PortName;
        var ports = System.IO.Ports.SerialPort.GetPortNames()
            .OrderBy(port => port, StringComparer.OrdinalIgnoreCase)
            .ToArray();

        _portSelector.Items.Clear();
        _portSelector.Items.AddRange(ports);
        if (selectedPort is not null && ports.Contains(selectedPort, StringComparer.OrdinalIgnoreCase))
        {
            _portSelector.SelectedItem = ports.First(port =>
                string.Equals(port, selectedPort, StringComparison.OrdinalIgnoreCase));
        }
        else if (ports.Length > 0)
        {
            _portSelector.SelectedIndex = 0;
        }
    }

    private void ToggleUsbConnection()
    {
        if (_serialReceiver is not null)
        {
            DisconnectUsb(resetSimulation: true);
            return;
        }

        if (_portSelector.SelectedItem is not string port ||
            !int.TryParse(_baudSelector.SelectedItem as string, out var baudRate))
        {
            MessageBox.Show(this, "Selecione uma porta USB/COM e uma velocidade serial.",
                "Entrada LIDAR", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        var receiver = new Esp32LidarSerialReceiver(port, baudRate, _beamCount);
        receiver.ScanReceived += OnExternalScanReceived;
        receiver.ProtocolError += OnSerialProtocolError;
        receiver.ReadError += OnSerialReadError;
        try
        {
            receiver.Start();
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or InvalidOperationException)
        {
            receiver.Dispose();
            MessageBox.Show(this, $"Não foi possível abrir {port}.\n\n{ex.Message}",
                "Entrada LIDAR", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return;
        }

        StopSimulation();
        Interlocked.Exchange(ref _latestScan, null);
        _usbMappingVersion++;
        _serialReceiver = receiver;
        _plannedPath = Array.Empty<PointF>();
        _simulator.SetBeamCount(_beamCount);
        _simulator.BeginExternalMapping();
        _navigator.Stop();
        _runButton.Enabled = false;
        _resetButton.Enabled = false;
        _mapSelector.Enabled = false;
        _portSelector.Enabled = false;
        _baudSelector.Enabled = false;
        _usbButton.Text = "Desconectar";
        _usbButton.BackColor = Color.FromArgb(165, 111, 53);
        _inputStatusLabel.Text = $"USB: {port} conectado; aguardando varredura";
        ResetNavigationControls();
        RefreshView();
        SaveSerialSettings(port, baudRate);
    }

    private void SaveSerialSettings(string port, int baudRate)
    {
        var settings = new SerialSettings(port, baudRate);
        try
        {
            _serialSettingsStorage.Save(settings);
            _serialSettings = settings;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidDataException)
        {
            MessageBox.Show(this, $"Conectado, mas não foi possível salvar a última porta e a velocidade.\n\n{ex.Message}",
                "Entrada LIDAR", MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }
    }

    private void DisconnectUsb(bool resetSimulation)
    {
        var receiver = _serialReceiver;
        _serialReceiver = null;
        Interlocked.Exchange(ref _latestScan, null);
        _usbMappingVersion++;
        _navigator.Stop();
        if (receiver is not null)
        {
            receiver.ScanReceived -= OnExternalScanReceived;
            receiver.ProtocolError -= OnSerialProtocolError;
            receiver.ReadError -= OnSerialReadError;
            receiver.Dispose();
        }

        _runButton.Enabled = true;
        _resetButton.Enabled = true;
        _mapSelector.Enabled = true;
        _portSelector.Enabled = true;
        _baudSelector.Enabled = true;
        _usbButton.Text = "Conectar ESP32 via USB";
        _usbButton.BackColor = Color.FromArgb(52, 85, 119);
        _inputStatusLabel.Text = "Fonte: simulador";
        ResetNavigationControls();
        if (resetSimulation)
        {
            StopSimulation();
            _plannedPath = Array.Empty<PointF>();
            _simulator.LoadMap(_simulator.CurrentMap);
            RefreshView();
        }
    }

    private void ToggleNavigation()
    {
        if (_serialReceiver is null)
        {
            return;
        }

        if (_navigator.IsActive)
        {
            _navigator.Stop();
            _inputStatusLabel.Text = _navigator.Status;
            ResetNavigationControls();
            return;
        }

        _navigator.Start();
        _navigateButton.Text = "Parar navegação";
        _navigateButton.BackColor = Color.FromArgb(165, 111, 53);
        foreach (var button in _commandButtons)
        {
            button.Enabled = false;
        }

        _inputStatusLabel.Text = _navigator.Status;
    }

    private void ResetNavigationControls()
    {
        var connected = _serialReceiver is not null;
        _navigateButton.Text = "Navegação autônoma";
        _navigateButton.BackColor = Color.FromArgb(52, 85, 119);
        _navigateButton.Enabled = connected;
        foreach (var button in _commandButtons)
        {
            button.Enabled = connected && !_navigator.IsActive;
        }

        UpdateCleanupButton();
    }

    private void SendManualCommand(RobotCommand command)
    {
        if (_serialReceiver is not { } receiver || _navigator.IsActive)
        {
            return;
        }

        try
        {
            receiver.SendCommand(RobotCommandProtocol.ToWire(command));
            _inputStatusLabel.Text = $"Comando enviado: {RobotCommandProtocol.ToWire(command)}";
        }
        catch (Exception ex) when (
            ex is IOException or InvalidOperationException or TimeoutException or UnauthorizedAccessException)
        {
            _inputStatusLabel.Text = $"Erro USB: {ex.Message}";
            MessageBox.Show(this, $"Não foi possível enviar o comando ao ESP32.\n\n{ex.Message}",
                "Navegação autônoma", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
    }

    private void UpdateAutonomousNavigation(Esp32LidarSerialReceiver receiver)
    {
        var wasActive = _navigator.IsActive;
        var command = _navigator.Update(new NavigationInput(
            _simulator.EstimatedPose,
            _simulator.CurrentScan,
            _simulator.MapPoints,
            _simulator.LaserCells,
            _simulator.IsAwaitingInitialAlignment,
            _simulator.IsLocalizationLost));
        _inputStatusLabel.Text = _navigator.Status;
        if (command is RobotCommand robotCommand)
        {
            try
            {
                receiver.SendCommand(RobotCommandProtocol.ToWire(robotCommand));
            }
            catch (Exception ex) when (
                ex is IOException or InvalidOperationException or TimeoutException or UnauthorizedAccessException)
            {
                _navigator.Stop();
                _inputStatusLabel.Text = $"Erro USB: {ex.Message}";
                ResetNavigationControls();
                MessageBox.Show(this, $"Não foi possível enviar o comando ao ESP32.\n\n{ex.Message}",
                    "Navegação autônoma", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return;
            }
        }

        if (wasActive && !_navigator.IsActive)
        {
            ResetNavigationControls();
            MessageBox.Show(this, _navigator.Status + ".",
                "Navegação autônoma", MessageBoxButtons.OK,
                _navigator.Phase == NavigationPhase.Completed ? MessageBoxIcon.Information : MessageBoxIcon.Warning);
        }
    }

    private void OnExternalScanReceived(IReadOnlyList<PointF> scan)
    {
        if (IsDisposed || !IsHandleCreated)
        {
            return;
        }

        // Only the newest scan matters; queueing every one would freeze the UI.
        if (Interlocked.Exchange(ref _latestScan, scan) is null)
        {
            BeginInvoke((Action)ProcessScans);
        }
    }

    private async void ProcessScans()
    {
        if (_processingScans)
        {
            return;
        }

        _processingScans = true;
        try
        {
            while (!IsDisposed && _serialReceiver is { } receiver &&
                Interlocked.Exchange(ref _latestScan, null) is { } scan)
            {
                var mappingVersion = _usbMappingVersion;
                var fix = await Task.Run(() => _simulator.LocateScan(scan));
                if (IsDisposed || receiver != _serialReceiver || mappingVersion != _usbMappingVersion)
                {
                    continue;
                }

                _simulator.ApplyScan(fix);
                _inputStatusLabel.Text = _simulator.IsAwaitingInitialAlignment
                    ? $"USB: aguardando canto de 90° ({scan.Count} pontos)"
                    : _simulator.IsLocalizationLost
                    ? $"USB: varredura ignorada ({scan.Count} pontos)"
                    : $"USB: varredura recebida ({scan.Count} pontos)";
                RefreshView(keepLaserHistory: true);
                if (_navigator.IsActive)
                {
                    UpdateAutonomousNavigation(receiver);
                }
            }
        }
        finally
        {
            _processingScans = false;
        }
    }

    private void OnSerialProtocolError(string message)
    {
        if (!IsDisposed && IsHandleCreated)
        {
            BeginInvoke((Action)(() =>
            {
                if (_serialReceiver is not null && !IsDisposed)
                {
                    _inputStatusLabel.Text = $"Formato ESP32 inválido: {message}";
                }
            }));
        }
    }

    private void OnSerialReadError(Exception exception)
    {
        if (!IsDisposed && IsHandleCreated)
        {
            BeginInvoke((Action)(() =>
            {
                if (_serialReceiver is not null && !IsDisposed)
                {
                    _inputStatusLabel.Text = $"Erro USB: {exception.Message}";
                }
            }));
        }
    }

    private void UpdatePoseLabel()
    {
        var text = _serialReceiver is not null && _simulator.IsAwaitingInitialAlignment
            ? "Pose inicial: aguardando canto de 90°"
            : FormatPoseLabel(_mapCanvas.RobotPose);
        if (_poseLabel.Text != text)
        {
            _poseLabel.Text = text;
        }
    }

    private static string FormatPoseLabel(Pose2D pose) =>
        $"Pose estimada: X {pose.X,5:F2} m   Y {pose.Y,5:F2} m   θ {pose.Theta * 180 / Math.PI,5:F1}°";

    private sealed class BufferedStatusBar : TableLayoutPanel
    {
        public BufferedStatusBar()
        {
            DoubleBuffered = true;
        }
    }

    private sealed class BufferedStatusLabel : Label
    {
        public BufferedStatusLabel()
        {
            DoubleBuffered = true;
        }
    }

    private sealed record MapOption(string Name, SimulatedMap Map)
    {
        public override string ToString() => Name;
    }
}

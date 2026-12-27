using System.Text.Json;

namespace LidarSlamDemo;

internal sealed class MapStorage
{
    internal const int CurrentVersion = 3;
    private const int LegacyGridWidth = 281;
    private const int LegacyGridHeight = 241;
    private const long MaxFileSize = 5 * 1024 * 1024;
    private readonly string _directory;

    public MapStorage()
        : this(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "LidarSlamDemo", "maps"))
    {
    }

    internal MapStorage(string directory)
    {
        _directory = directory;
    }

    public void Save(SavedMap map)
    {
        if (map.Version != CurrentVersion)
        {
            throw new InvalidDataException("A versão do mapa não é compatível com a gravação.");
        }

        Validate(map, map.Environment);
        var path = GetPath(map.Environment);
        Directory.CreateDirectory(_directory);
        var temporaryPath = Path.Combine(_directory, $"{Guid.NewGuid():N}.tmp");
        var temporaryCreated = false;
        try
        {
            using (var stream = new FileStream(temporaryPath, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            {
                temporaryCreated = true;
                JsonSerializer.Serialize(stream, map, SlamJsonContext.Default.SavedMap);
                stream.Flush(flushToDisk: true);
            }

            File.Move(temporaryPath, path, overwrite: true);
            temporaryCreated = false;
        }
        finally
        {
            if (temporaryCreated)
            {
                File.Delete(temporaryPath);
            }
        }
    }

    public SavedMap? Load(SimulatedMap map)
    {
        var path = GetPath(map);
        try
        {
            using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            if (stream.Length > MaxFileSize)
            {
                throw new InvalidDataException("O arquivo do mapa é muito grande.");
            }

            var saved = JsonSerializer.Deserialize(stream, SlamJsonContext.Default.SavedMap)
                ?? throw new InvalidDataException("O arquivo do mapa está vazio.");
            if (saved.TemporaryCells is null)
            {
                saved = saved with { TemporaryCells = [] };
            }

            Validate(saved, map);
            return saved.Version switch
            {
                1 => UpgradeLegacyMap(saved),
                2 => UpgradeVersion2Map(saved),
                _ => saved
            };
        }
        catch (FileNotFoundException)
        {
            return null;
        }
        catch (DirectoryNotFoundException)
        {
            return null;
        }
    }

    public void Delete(SimulatedMap map)
    {
        try
        {
            File.Delete(GetPath(map));
        }
        catch (DirectoryNotFoundException)
        {
        }
    }

    private string GetPath(SimulatedMap map)
    {
        var fileName = map switch
        {
            SimulatedMap.TwoRooms => "dois-comodos.json",
            SimulatedMap.OpenRoom => "sala-aberta.json",
            SimulatedMap.IslandRoom => "sala-com-ilha.json",
            SimulatedMap.CorridorRooms => "corredor-central.json",
            SimulatedMap.Maze => "labirinto.json",
            _ => throw new ArgumentOutOfRangeException(nameof(map))
        };
        return Path.Combine(_directory, fileName);
    }

    private static void Validate(SavedMap saved, SimulatedMap expectedMap)
    {
        var cellCount = saved.Version == 1
            ? LegacyGridWidth * LegacyGridHeight
            : SlamSimulator.GridWidth * SlamSimulator.GridHeight;
        if ((saved.Version != 1 && saved.Version != 2 && saved.Version != CurrentVersion) ||
            saved.Environment != expectedMap ||
            saved.WallCells is null || saved.TemporaryCells is null || saved.LaserCells is null || saved.Scan is null ||
            saved.WallCells.Length > cellCount || saved.TemporaryCells.Length > cellCount ||
            saved.LaserCells.Length > cellCount ||
            saved.Scan.Length > 180 || saved.ScanCount < 1 ||
            !double.IsFinite(saved.Pose.X) || !double.IsFinite(saved.Pose.Y) || !double.IsFinite(saved.Pose.Theta) ||
            saved.Pose.X < SlamSimulator.GridOriginX ||
            saved.Pose.X > SlamSimulator.GridOriginX + (SlamSimulator.GridWidth - 1) * SlamSimulator.GridResolution ||
            saved.Pose.Y < SlamSimulator.GridOriginY ||
            saved.Pose.Y > SlamSimulator.GridOriginY + (SlamSimulator.GridHeight - 1) * SlamSimulator.GridResolution ||
            Math.Abs(saved.Pose.Theta) > Math.PI ||
            (saved.MatchError is double error && (!double.IsFinite(error) || error < 0)) ||
            saved.Scan.Any(point => !float.IsFinite(point.X) || !float.IsFinite(point.Y) ||
                                    Math.Abs(point.X) > 7.5f || Math.Abs(point.Y) > 7.5f) ||
            !ValidCells(saved.WallCells, cellCount) || !ValidCells(saved.TemporaryCells, cellCount) ||
            !ValidCells(saved.LaserCells, cellCount) || Overlaps(saved.WallCells, saved.TemporaryCells))
        {
            throw new InvalidDataException("O arquivo do mapa contém dados inválidos ou incompatíveis.");
        }
    }

    private static SavedMap UpgradeLegacyMap(SavedMap saved)
    {
        var walls = saved.WallCells.Select(ConvertLegacyCell).ToArray();
        var laser = new List<int>(saved.LaserCells.Length * 4);
        foreach (var oldIndex in saved.LaserCells)
        {
            var x = oldIndex % LegacyGridWidth * 2;
            var y = oldIndex / LegacyGridWidth * 2;
            for (var dy = 0; dy <= 1 && y + dy < SlamSimulator.GridHeight; dy++)
            {
                for (var dx = 0; dx <= 1 && x + dx < SlamSimulator.GridWidth; dx++)
                {
                    laser.Add((y + dy) * SlamSimulator.GridWidth + x + dx);
                }
            }
        }

        return saved with
        {
            Version = CurrentVersion,
            WallCells = walls,
            TemporaryCells = [],
            LaserCells = laser.ToArray()
        };
    }

    private static SavedMap UpgradeVersion2Map(SavedMap saved) =>
        saved with { Version = CurrentVersion, TemporaryCells = [] };

    private static int ConvertLegacyCell(int index) =>
        index / LegacyGridWidth * 2 * SlamSimulator.GridWidth + index % LegacyGridWidth * 2;

    private static bool ValidCells(int[] cells, int cellCount) =>
        cells.All(cell => cell >= 0 && cell < cellCount) && cells.Distinct().Count() == cells.Length;

    private static bool Overlaps(int[] first, int[] second)
    {
        if (first.Length == 0 || second.Length == 0)
        {
            return false;
        }

        var cells = new HashSet<int>(first);
        return second.Any(cells.Contains);
    }
}

internal sealed record SavedMap
{
    public required int Version { get; init; }
    public required SimulatedMap Environment { get; init; }
    public required Pose2D Pose { get; init; }
    public required int[] WallCells { get; init; }
    public int[] TemporaryCells { get; init; } = [];
    public required int[] LaserCells { get; init; }
    public required SavedPoint[] Scan { get; init; }
    public required int ScanCount { get; init; }
    public required double? MatchError { get; init; }
}

internal readonly record struct SavedPoint(float X, float Y);

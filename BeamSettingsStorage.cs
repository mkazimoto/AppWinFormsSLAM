using System.Text.Json;

namespace LidarSlamDemo;

internal sealed class BeamSettingsStorage
{
    private const int MaxFileSize = 256;
    private readonly string _directory;

    public BeamSettingsStorage()
        : this(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "LidarSlamDemo"))
    {
    }

    internal BeamSettingsStorage(string directory)
    {
        _directory = directory;
    }

    public BeamSettings? Load()
    {
        var path = Path.Combine(_directory, "beam-settings.json");
        try
        {
            using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            if (stream.Length > MaxFileSize)
            {
                return null;
            }

            var settings = JsonSerializer.Deserialize(stream, SlamJsonContext.Default.BeamSettings);
            return BeamSettings.IsValid(settings) ? settings : null;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            return null;
        }
    }

    public void Save(BeamSettings settings)
    {
        if (!BeamSettings.IsValid(settings))
        {
            throw new InvalidDataException("O número de feixes deve ser 90, 180 ou 360.");
        }

        Directory.CreateDirectory(_directory);
        var path = Path.Combine(_directory, "beam-settings.json");
        var temporaryPath = Path.Combine(_directory, $"{Guid.NewGuid():N}.tmp");
        var temporaryCreated = false;
        try
        {
            using (var stream = new FileStream(temporaryPath, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            {
                temporaryCreated = true;
                JsonSerializer.Serialize(stream, settings, SlamJsonContext.Default.BeamSettings);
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
}

internal sealed record BeamSettings(int BeamCount)
{
    public static bool IsValid(BeamSettings? settings) =>
        settings is not null && LidarBeamSettings.IsSupported(settings.BeamCount);
}

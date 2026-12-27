using System.Text.Json;

namespace LidarSlamDemo;

internal sealed class SerialSettingsStorage
{
    private const int MaxFileSize = 1024;
    private readonly string _directory;

    public SerialSettingsStorage()
        : this(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "LidarSlamDemo"))
    {
    }

    internal SerialSettingsStorage(string directory)
    {
        _directory = directory;
    }

    public SerialSettings? Load()
    {
        var path = Path.Combine(_directory, "serial-settings.json");
        try
        {
            using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            if (stream.Length > MaxFileSize)
            {
                return null;
            }

            var settings = JsonSerializer.Deserialize(stream, SlamJsonContext.Default.SerialSettings);
            return SerialSettings.IsValid(settings) ? settings : null;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            return null;
        }
    }

    public void Save(SerialSettings settings)
    {
        if (!SerialSettings.IsValid(settings))
        {
            throw new InvalidDataException("A porta e a velocidade serial são inválidas.");
        }

        Directory.CreateDirectory(_directory);
        var path = Path.Combine(_directory, "serial-settings.json");
        var temporaryPath = Path.Combine(_directory, $"{Guid.NewGuid():N}.tmp");
        var temporaryCreated = false;
        try
        {
            using (var stream = new FileStream(temporaryPath, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            {
                temporaryCreated = true;
                JsonSerializer.Serialize(stream, settings, SlamJsonContext.Default.SerialSettings);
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

internal sealed record SerialSettings(string PortName, int BaudRate)
{
    public static bool IsValid(SerialSettings? settings) =>
        settings is not null &&
        !string.IsNullOrWhiteSpace(settings.PortName) &&
        settings.PortName.Length <= 64 &&
        settings.BaudRate > 0;
}

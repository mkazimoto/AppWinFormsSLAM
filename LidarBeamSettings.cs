namespace LidarSlamDemo;

internal static class LidarBeamSettings
{
    public const int Default = 360;
    public const int MaxBeamCount = 360;
    public static IReadOnlyList<int> SupportedCounts { get; } = [180, 360];

    public static bool IsSupported(int beamCount) => beamCount is 180 or 360;

    public static void Validate(int beamCount)
    {
        if (!IsSupported(beamCount))
        {
            throw new ArgumentOutOfRangeException(nameof(beamCount), beamCount,
                "O número de feixes deve ser 180 ou 360.");
        }
    }
}

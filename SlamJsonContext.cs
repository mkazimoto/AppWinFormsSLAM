using System.Text.Json.Serialization;

namespace LidarSlamDemo;

[JsonSerializable(typeof(SavedMap))]
[JsonSerializable(typeof(SerialSettings))]
[JsonSerializable(typeof(BeamSettings))]
internal partial class SlamJsonContext : JsonSerializerContext
{
}

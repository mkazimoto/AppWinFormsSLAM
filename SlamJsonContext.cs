using System.Text.Json.Serialization;

namespace LidarSlamDemo;

[JsonSerializable(typeof(SavedMap))]
[JsonSerializable(typeof(SerialSettings))]
internal partial class SlamJsonContext : JsonSerializerContext
{
}

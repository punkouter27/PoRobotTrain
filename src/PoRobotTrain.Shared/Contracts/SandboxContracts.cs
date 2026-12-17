using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

// Background job progress (docs/service_api.md). Field names follow the Python behaviour service (snake_case).

/// <summary>Background job progress in /status ("@progress k/n" lines of a running job), null when idle.</summary>
public sealed record JobProgressDto(
    [property: JsonPropertyName("job")] string? Job,
    [property: JsonPropertyName("done")] int Done,
    [property: JsonPropertyName("total")] int Total);

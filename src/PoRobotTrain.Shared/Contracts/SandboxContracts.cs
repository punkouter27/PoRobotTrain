using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

// Voice intent and job progress (docs/service_api.md). Field names follow the Python behaviour service (snake_case).

// ---------------------------------------------------------------------------------------------- voice (#11)

public sealed record AssistantInterpretRequest(
    [property: JsonPropertyName("text")] string Text,
    [property: JsonPropertyName("arm_unlocked")] bool ArmUnlocked = false);

public sealed record AssistantInterpretResponse(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("kind")] string Kind,
    [property: JsonPropertyName("id")] string? Id = null,
    [property: JsonPropertyName("label")] string? Label = null,
    [property: JsonPropertyName("amplitude")] double? Amplitude = null,
    [property: JsonPropertyName("joint")] string? Joint = null,
    [property: JsonPropertyName("deg")] double? Deg = null,
    [property: JsonPropertyName("blocked")] bool Blocked = false,
    [property: JsonPropertyName("score")] double? Score = null,
    [property: JsonPropertyName("note")] string? Note = null,
    [property: JsonPropertyName("say")] string? Say = null);

// ---------------------------------------------------------------------------------------- job progress

/// <summary>Background job progress in /status ("@progress k/n" lines of a running job), null when idle.</summary>
public sealed record JobProgressDto(
    [property: JsonPropertyName("job")] string? Job,
    [property: JsonPropertyName("done")] int Done,
    [property: JsonPropertyName("total")] int Total);

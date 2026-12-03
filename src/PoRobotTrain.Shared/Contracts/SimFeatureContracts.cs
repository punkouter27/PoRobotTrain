using System.Text.Json;
using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

// Robot diagnosis and taught poses (docs/sim_features.md): the sim-vs-real gap check over logged runs (#4) and taught
// head poses (#14). Field names follow the Python behaviour service (snake_case). Nothing here moves the robot.

/// <summary>#4: a logged run (logs/*.csv). target: sim | real.</summary>
public sealed record RunInfoDto(
    [property: JsonPropertyName("file")] string File,
    [property: JsonPropertyName("skill")] string? Skill = null,
    [property: JsonPropertyName("target")] string? Target = null,
    [property: JsonPropertyName("stamp")] string? Stamp = null);

public sealed record RunsDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("runs")] List<RunInfoDto>? Runs = null,
    [property: JsonPropertyName("error")] string? Error = null);

/// <summary>#4: compare two runs. a / b are file names inside logs/ (no paths).</summary>
public sealed record GapRequest(
    [property: JsonPropertyName("a")] string A,
    [property: JsonPropertyName("b")] string B,
    [property: JsonPropertyName("tol_deg")] double TolDeg = 5.0);

/// <summary>#4: a_deg / b_deg / err_deg are [time][joint]; max_deg / rms_deg are per joint.</summary>
public sealed record GapResultDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("joints")] List<string>? Joints = null,
    [property: JsonPropertyName("t")] double[]? T = null,
    [property: JsonPropertyName("a_deg")] List<double[]>? ADeg = null,
    [property: JsonPropertyName("b_deg")] List<double[]>? BDeg = null,
    [property: JsonPropertyName("err_deg")] List<double[]>? ErrDeg = null,
    [property: JsonPropertyName("max_deg")] double[]? MaxDeg = null,
    [property: JsonPropertyName("rms_deg")] double[]? RmsDeg = null,
    [property: JsonPropertyName("pass")] bool? Pass = null,
    [property: JsonPropertyName("error")] string? Error = null);

/// <summary>#14: a taught head pose; it becomes skill pose_&lt;id&gt;. The id is kept as raw JSON (number or string)
/// so a delete sends back exactly what the service gave.</summary>
public sealed record TaughtPoseDto(
    [property: JsonPropertyName("id")] JsonElement? Id = null,
    [property: JsonPropertyName("name")] string? Name = null,
    [property: JsonPropertyName("yaw_deg")] double? YawDeg = null,
    [property: JsonPropertyName("pitch_deg")] double? PitchDeg = null,
    [property: JsonPropertyName("skill")] string? Skill = null)
{
    /// <summary>The id as text (for display, keys and the skill name fallback).</summary>
    [JsonIgnore]
    public string IdText => Id is { } e ? e.ValueKind == JsonValueKind.String ? e.GetString() ?? string.Empty : e.GetRawText() : string.Empty;

    /// <summary>A taught pose has an id and both angles; GET /poses may also list the console's preset poses.</summary>
    [JsonIgnore]
    public bool IsTaught => Id is { ValueKind: JsonValueKind.String or JsonValueKind.Number } && YawDeg is not null && PitchDeg is not null;

    /// <summary>The head skill this pose becomes.</summary>
    [JsonIgnore]
    public string SkillId => string.IsNullOrEmpty(Skill) ? "pose_" + IdText : Skill;
}

public sealed record TaughtPosesDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("poses")] List<TaughtPoseDto>? Poses = null,
    [property: JsonPropertyName("error")] string? Error = null)
{
    [JsonIgnore]
    public IReadOnlyList<TaughtPoseDto> Taught => (Poses ?? []).Where(p => p.IsTaught).ToList();
}

/// <summary>#14: name 1..32 chars [A-Za-z0-9 _-], yaw -30..30, pitch -15..20 (TaughtPoseRequestValidator).</summary>
public sealed record TaughtPoseRequest(
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("yaw_deg")] double YawDeg,
    [property: JsonPropertyName("pitch_deg")] double PitchDeg);

public sealed record TaughtPoseResultDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("pose")] TaughtPoseDto? Pose = null,
    [property: JsonPropertyName("error")] string? Error = null);

public sealed record TaughtPoseDeleteRequest(
    [property: JsonPropertyName("id")] JsonElement Id);

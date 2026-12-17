using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

// Operator console (docs/service_api.md). Field names follow the Python behaviour service
// (snake_case). The .NET API forwards these paths unchanged under /api/robot/....

// ------------------------------------------------------------------------------------------------ status extras

public sealed record PreflightBriefDto(
    [property: JsonPropertyName("complete")] bool Complete = false,
    [property: JsonPropertyName("open")] int Open = 0,
    [property: JsonPropertyName("reason")] string? Reason = null);

public sealed record ConsoleStatusDto(
    [property: JsonPropertyName("limits")] Dictionary<string, double>? Limits = null,
    [property: JsonPropertyName("limits_tightened")] List<string>? LimitsTightened = null,
    [property: JsonPropertyName("event_counts")] Dictionary<string, int>? EventCounts = null,
    [property: JsonPropertyName("preflight")] PreflightBriefDto? Preflight = null);

// ------------------------------------------------------------------------------------------------ monitoring

public sealed record HealthRowDto(
    [property: JsonPropertyName("section")] string Section,
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("optional")] bool Optional,
    [property: JsonPropertyName("ms")] double Ms,
    [property: JsonPropertyName("detail")] string? Detail);

public sealed record HealthDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("overall")] string Overall,
    [property: JsonPropertyName("failing")] int Failing,
    [property: JsonPropertyName("rows")] List<HealthRowDto> Rows,
    [property: JsonPropertyName("checked_at")] double CheckedAt);

public sealed record EventDto(
    [property: JsonPropertyName("id")] int Id,
    [property: JsonPropertyName("at")] double At,
    [property: JsonPropertyName("level")] string Level,
    [property: JsonPropertyName("kind")] string Kind,
    [property: JsonPropertyName("message")] string Message,
    [property: JsonPropertyName("source")] string? Source = null,
    [property: JsonPropertyName("joint")] string? Joint = null);

public sealed record EventsDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("events")] List<EventDto> Events,
    [property: JsonPropertyName("counts")] Dictionary<string, int> Counts);

public sealed record HottestDto(
    [property: JsonPropertyName("joint")] string Joint,
    [property: JsonPropertyName("temp_c")] int TempC);

public sealed record TempHistoryDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("source")] string Source,
    [property: JsonPropertyName("warn_c")] int WarnC,
    [property: JsonPropertyName("crit_c")] int CritC,
    [property: JsonPropertyName("joint_names")] List<string> JointNames,
    [property: JsonPropertyName("t")] List<double> T,
    [property: JsonPropertyName("series")] List<List<int>> Series,
    [property: JsonPropertyName("latest")] List<int>? Latest = null,
    [property: JsonPropertyName("peak")] List<int>? Peak = null,
    [property: JsonPropertyName("rate_c_per_min")] List<double?>? RateCPerMin = null,
    [property: JsonPropertyName("hottest")] HottestDto? Hottest = null);

public sealed record PowerDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("source")] string Source,
    [property: JsonPropertyName("available")] bool Available,
    [property: JsonPropertyName("latest_v")] double? LatestV,
    [property: JsonPropertyName("soc_pct")] double? SocPct,
    [property: JsonPropertyName("minutes_left")] double? MinutesLeft,
    [property: JsonPropertyName("series_cells")] int SeriesCells,
    [property: JsonPropertyName("assumption")] string Assumption,
    [property: JsonPropertyName("current_a")] double? CurrentA,
    [property: JsonPropertyName("current_note")] string? CurrentNote,
    [property: JsonPropertyName("t")] List<double> T,
    [property: JsonPropertyName("bus_v")] List<double> BusV,
    [property: JsonPropertyName("cell_v")] double? CellV = null,
    [property: JsonPropertyName("trend_v_per_min")] double? TrendVPerMin = null,
    [property: JsonPropertyName("low")] bool Low = false);

public sealed record ImuCheckDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("source")] string Source,
    [property: JsonPropertyName("available")] bool Available,
    [property: JsonPropertyName("verdict")] string Verdict,
    [property: JsonPropertyName("samples")] int Samples,
    [property: JsonPropertyName("notes")] List<string> Notes,
    [property: JsonPropertyName("window_s")] double? WindowS = null,
    [property: JsonPropertyName("rpy_deg")] List<double>? RpyDeg = null,
    [property: JsonPropertyName("gravity_body")] List<double>? GravityBody = null,
    [property: JsonPropertyName("tilt_deg")] double? TiltDeg = null,
    [property: JsonPropertyName("roll_std_deg")] double? RollStdDeg = null,
    [property: JsonPropertyName("pitch_std_deg")] double? PitchStdDeg = null,
    [property: JsonPropertyName("yaw_drift_deg_per_min")] double? YawDriftDegPerMin = null,
    [property: JsonPropertyName("still")] bool? Still = null);

public sealed record PolicyVersionDto(
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("policy_sha256")] string PolicySha256,
    [property: JsonPropertyName("expected_sha256")] string? ExpectedSha256,
    [property: JsonPropertyName("gate")] string Gate,
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("trained_at")] string? TrainedAt,
    [property: JsonPropertyName("num_obs")] int? NumObs,
    [property: JsonPropertyName("num_actions")] int? NumActions,
    [property: JsonPropertyName("joint_map_sha256")] string? JointMapSha256,
    [property: JsonPropertyName("joint_map_matches")] bool? JointMapMatches);

public sealed record RepoVersionDto(
    [property: JsonPropertyName("commit")] string? Commit,
    [property: JsonPropertyName("dirty_files")] int? DirtyFiles);

public sealed record RobotVersionDto(
    [property: JsonPropertyName("firmware")] string? Firmware,
    [property: JsonPropertyName("note")] string? Note);

public sealed record VersionsDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("service")] string Service,
    [property: JsonPropertyName("repo")] RepoVersionDto Repo,
    [property: JsonPropertyName("python")] string Python,
    [property: JsonPropertyName("packages")] Dictionary<string, string> Packages,
    [property: JsonPropertyName("robot")] RobotVersionDto Robot,
    [property: JsonPropertyName("policies")] List<PolicyVersionDto> Policies,
    [property: JsonPropertyName("warnings")] List<string> Warnings);

/// <summary>One check of a saved diagnostics run (RobotControl/behaviours/diagnostics.py): pass | warn | fail.</summary>
public sealed record DiagnosticsRowDto(
    [property: JsonPropertyName("id")] string Id,
    [property: JsonPropertyName("label")] string Label,
    [property: JsonPropertyName("status")] string Status,
    [property: JsonPropertyName("detail")] string Detail);

/// <summary>A read-only diagnostics run of the real R1 (docs/prd.md), saved with its date.</summary>
public sealed record DiagnosticsReportDto(
    [property: JsonPropertyName("overall")] string Overall,
    [property: JsonPropertyName("passed")] bool Passed,
    [property: JsonPropertyName("rows")] List<DiagnosticsRowDto> Rows,
    [property: JsonPropertyName("at")] double At = 0,
    [property: JsonPropertyName("stamp")] string? Stamp = null,
    [property: JsonPropertyName("local_date")] string? LocalDate = null,
    [property: JsonPropertyName("ok")] bool Ok = true,
    [property: JsonPropertyName("error")] string? Error = null);

/// <summary>Saved runs, newest first, and today's passing run (null = powered runs stay locked).</summary>
public sealed record DiagnosticsHistoryDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("runs")] List<DiagnosticsReportDto> Runs,
    [property: JsonPropertyName("today")] DiagnosticsReportDto? Today = null);

public sealed record EstopResultDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("stopped")] List<string>? Stopped = null,
    [property: JsonPropertyName("note")] string? Note = null,
    [property: JsonPropertyName("error")] string? Error = null,
    // confirmed | unconfirmed | read_only | idle: whether the physical R1 answered the red STOP
    [property: JsonPropertyName("robot")] string? Robot = null);

// ------------------------------------------------------------------------------------------------ session limits & pre-flight

public sealed record LimitSpecDto(
    [property: JsonPropertyName("max")] double Max,
    [property: JsonPropertyName("min")] double Min,
    [property: JsonPropertyName("unit")] string Unit,
    [property: JsonPropertyName("label")] string Label);

public sealed record LimitsDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("values")] Dictionary<string, double>? Values = null,
    [property: JsonPropertyName("specs")] Dictionary<string, LimitSpecDto>? Specs = null,
    [property: JsonPropertyName("tightened")] List<string>? Tightened = null,
    [property: JsonPropertyName("changed_at")] double? ChangedAt = null,
    [property: JsonPropertyName("error")] string? Error = null);

public sealed record LimitsRequest(
    [property: JsonPropertyName("values")] Dictionary<string, double> Values);

public sealed record PreflightItemDto(
    [property: JsonPropertyName("id")] string Id,
    [property: JsonPropertyName("label")] string Label,
    [property: JsonPropertyName("kind")] string Kind,
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("detail")] string? Detail);

public sealed record PreflightDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("complete")] bool Complete,
    [property: JsonPropertyName("items")] List<PreflightItemDto> Items,
    [property: JsonPropertyName("missing")] List<string> Missing,
    [property: JsonPropertyName("valid_for_s")] double? ValidForS = null);

// ------------------------------------------------------------------------------------------------ help docs

public sealed record DocInfoDto(
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("title")] string Title,
    [property: JsonPropertyName("bytes")] long Bytes);

public sealed record DocsDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("docs")] List<DocInfoDto> Docs);

public sealed record DocTextDto(
    [property: JsonPropertyName("ok")] bool Ok,
    [property: JsonPropertyName("name")] string? Name = null,
    [property: JsonPropertyName("title")] string? Title = null,
    [property: JsonPropertyName("markdown")] string? Markdown = null,
    [property: JsonPropertyName("error")] string? Error = null);

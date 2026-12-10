using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

// UNITE brains and robot bench work (docs/service_api.md section 9; RobotControl/behaviours/unite_desk.py). Field
// names follow the Python behaviour service (snake_case); the .NET API forwards these paths unchanged.

// ------------------------------------------------------------------------------------------------ library

public sealed record UniteBrainDto(
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("dir")] string? Dir = null,
    [property: JsonPropertyName("source")] string? Source = null,
    [property: JsonPropertyName("sha16")] string Sha16 = "",
    [property: JsonPropertyName("creature")] string? Creature = null,
    [property: JsonPropertyName("skill")] string? Skill = null,
    [property: JsonPropertyName("tier")] string? Tier = null,
    [property: JsonPropertyName("portable")] bool Portable = false,
    [property: JsonPropertyName("posture")] string Posture = "standing",
    [property: JsonPropertyName("posture_portable")] bool? PosturePortable = null,
    [property: JsonPropertyName("robot_ready")] bool RobotReady = false,
    [property: JsonPropertyName("not_portable")] List<string>? NotPortable = null,
    [property: JsonPropertyName("corners")] Dictionary<string, bool>? Corners = null,
    [property: JsonPropertyName("command_ranges")] Dictionary<string, List<double>>? CommandRanges = null,
    [property: JsonPropertyName("command_meaning")] Dictionary<string, string>? CommandMeaning = null,
    [property: JsonPropertyName("playable")] bool Playable = false,
    [property: JsonPropertyName("why_not_playable")] string? WhyNotPlayable = null,
    [property: JsonPropertyName("accepted")] bool? Accepted = null,
    [property: JsonPropertyName("refused")] string? Refused = null,
    [property: JsonPropertyName("accepted_at")] string? AcceptedAt = null,
    [property: JsonPropertyName("accepting")] bool Accepting = false);

public sealed record StoreBrainDto(
    [property: JsonPropertyName("name")] string? Name = null,
    [property: JsonPropertyName("creature")] string? Creature = null,
    [property: JsonPropertyName("skill")] string? Skill = null,
    [property: JsonPropertyName("tier")] string? Tier = null,
    [property: JsonPropertyName("portable")] bool Portable = false,
    [property: JsonPropertyName("robot_ready")] bool RobotReady = false,
    [property: JsonPropertyName("sha16")] string? Sha16 = null,
    [property: JsonPropertyName("published")] string? Published = null,
    [property: JsonPropertyName("local_path")] string? LocalPath = null,
    [property: JsonPropertyName("fetch_command")] string? FetchCommand = null);

public sealed record BrainStoreDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("path")] string? Path = null,
    [property: JsonPropertyName("count")] int Count = 0,
    [property: JsonPropertyName("brains")] List<StoreBrainDto>? Brains = null,
    [property: JsonPropertyName("error")] string? Error = null);

public sealed record UniteLibraryDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("dirs")] List<string>? Dirs = null,
    [property: JsonPropertyName("brains")] List<UniteBrainDto>? Brains = null,
    [property: JsonPropertyName("store")] BrainStoreDto? Store = null,
    [property: JsonPropertyName("errors")] List<string>? Errors = null);

public sealed record AcceptRequest(
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("seconds")] double Seconds = 20,
    [property: JsonPropertyName("require_posture")] string? RequirePosture = null);

public sealed record TwinSummaryDto(
    [property: JsonPropertyName("falls")] double? Falls = null,
    [property: JsonPropertyName("standing_at_end")] bool? StandingAtEnd = null,
    [property: JsonPropertyName("worst_tilt_deg")] double? WorstTiltDeg = null,
    [property: JsonPropertyName("drift_m")] double? DriftM = null,
    [property: JsonPropertyName("scene")] string? Scene = null,
    [property: JsonPropertyName("track_rms_rad")] double? TrackRmsRad = null);

public sealed record AcceptVerdictDto(
    [property: JsonPropertyName("accepted")] bool Accepted = false,
    [property: JsonPropertyName("refused")] string? Refused = null,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("portable")] bool? Portable = null,
    [property: JsonPropertyName("posture")] string? Posture = null,
    [property: JsonPropertyName("posture_portable")] bool? PosturePortable = null,
    [property: JsonPropertyName("twin")] TwinSummaryDto? Twin = null,
    [property: JsonPropertyName("twin_realistic")] TwinSummaryDto? TwinRealistic = null,
    [property: JsonPropertyName("evidence")] string? Evidence = null);

public sealed record AcceptStateDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("sha16")] string? Sha16 = null,
    [property: JsonPropertyName("running")] bool Running = false,
    [property: JsonPropertyName("verdict")] AcceptVerdictDto? Verdict = null,
    [property: JsonPropertyName("error")] string? Error = null);

// ------------------------------------------------------------------------------------------------ twin player

public sealed record PlayStartRequest(
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("scene")] string Scene = "auto",
    [property: JsonPropertyName("command")] double[]? Command = null);

public sealed record PlayCommandRequest([property: JsonPropertyName("command")] double[] Command);

public sealed record BasePoseDto(
    [property: JsonPropertyName("pos")] List<double> Pos,
    [property: JsonPropertyName("quat")] List<double> Quat);

public sealed record PlayInfoDto(
    [property: JsonPropertyName("path")] string? Path = null,
    [property: JsonPropertyName("name")] string? Name = null,
    [property: JsonPropertyName("skill")] string? Skill = null,
    [property: JsonPropertyName("posture")] string? Posture = null,
    [property: JsonPropertyName("scene")] string? Scene = null);

public sealed record PlayStateDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("running")] bool Running = false,
    [property: JsonPropertyName("resets")] int Resets = 0,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("path")] string? Path = null,
    [property: JsonPropertyName("name")] string? Name = null,
    [property: JsonPropertyName("skill")] string? Skill = null,
    [property: JsonPropertyName("posture")] string? Posture = null,
    [property: JsonPropertyName("scene")] string? Scene = null,
    [property: JsonPropertyName("ranges")] Dictionary<string, List<double>>? Ranges = null,
    [property: JsonPropertyName("t")] double T = 0,
    [property: JsonPropertyName("q")] List<double>? Q = null,
    [property: JsonPropertyName("base")] BasePoseDto? Base = null,
    [property: JsonPropertyName("command")] List<double>? Command = null,
    [property: JsonPropertyName("requested")] List<double>? Requested = null,
    [property: JsonPropertyName("phase")] double? Phase = null,
    [property: JsonPropertyName("ended")] bool Ended = false,
    [property: JsonPropertyName("track_rms_rad")] double? TrackRmsRad = null,
    [property: JsonPropertyName("last")] PlayInfoDto? Last = null);

public sealed record PlayCommandResultDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("command")] List<double>? Command = null);

// ------------------------------------------------------------------------------------------------ bring-up

public sealed record GateCheckDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("why")] List<string>? Why = null);

public sealed record StageVerdictDto(
    [property: JsonPropertyName("passed")] bool Passed = false,
    [property: JsonPropertyName("allowed")] bool Allowed = false,
    [property: JsonPropertyName("why")] List<string>? Why = null);

public sealed record LastStageDto(
    [property: JsonPropertyName("path")] string? Path = null,
    [property: JsonPropertyName("stage")] string? Stage = null,
    [property: JsonPropertyName("target")] string? Target = null,
    [property: JsonPropertyName("observe")] bool? Observe = null,
    [property: JsonPropertyName("at")] double At = 0);

public sealed record GateStatusDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("brain")] string? Brain = null,
    [property: JsonPropertyName("policy_sha256")] string? PolicySha256 = null,
    [property: JsonPropertyName("posture")] string? Posture = null,
    [property: JsonPropertyName("checks")] Dictionary<string, GateCheckDto>? Checks = null,
    [property: JsonPropertyName("robot_ready")] GateCheckDto? RobotReady = null,
    [property: JsonPropertyName("stages")] Dictionary<string, StageVerdictDto>? Stages = null,
    [property: JsonPropertyName("next_stage")] string? NextStage = null,
    [property: JsonPropertyName("stage_list")] List<string>? StageList = null,
    [property: JsonPropertyName("robot_connected")] bool RobotConnected = false,
    [property: JsonPropertyName("preflight")] PreflightBriefDto? Preflight = null,
    [property: JsonPropertyName("last_stage")] LastStageDto? LastStage = null);

public sealed record BrainStageRequest(
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("stage")] string Stage,
    [property: JsonPropertyName("balance_brain_path")] string? BalanceBrainPath = null);

public sealed record StageStartRequest(
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("stage")] string Stage,
    [property: JsonPropertyName("target")] string Target,
    [property: JsonPropertyName("command")] double[] Command,
    [property: JsonPropertyName("confirm_text")] string? ConfirmText = null,
    [property: JsonPropertyName("duration")] double? Duration = null,
    [property: JsonPropertyName("observe")] bool Observe = false,
    [property: JsonPropertyName("active_joints")] string[]? ActiveJoints = null,
    [property: JsonPropertyName("gain_scale")] double? GainScale = null,
    [property: JsonPropertyName("balance_brain_path")] string? BalanceBrainPath = null,
    [property: JsonPropertyName("balance_hold_s")] double? BalanceHoldS = null);

/// <summary>The robot's PoRobotTrain code against this PC's (GET robot/kit): a brain is only sent to a robot on the same code.</summary>
public sealed record RobotKitDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("connected")] bool Connected = false,
    [property: JsonPropertyName("laptop")] string? Laptop = null,
    [property: JsonPropertyName("robot")] string? Robot = null,
    [property: JsonPropertyName("current")] bool? Current = null,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("updating")] bool Updating = false,
    [property: JsonPropertyName("last_update")] JobResultDto? LastUpdate = null);

/// <summary>Any bench action's reply: ok, a started job, a copied file, or the refusal (needs_robot when the R1 is off).</summary>
public sealed record BenchResultDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("needs_robot")] bool NeedsRobot = false,
    [property: JsonPropertyName("job")] string? Job = null,
    [property: JsonPropertyName("remote")] string? Remote = null,
    [property: JsonPropertyName("ticket_hours")] double? TicketHours = null,
    [property: JsonPropertyName("real_log")] string? RealLog = null,
    [property: JsonPropertyName("running")] bool? Running = null,
    [property: JsonPropertyName("sha16")] string? Sha16 = null);

public sealed record BringupReportRequest(
    [property: JsonPropertyName("path")] string Path,
    [property: JsonPropertyName("stage")] string Stage,
    [property: JsonPropertyName("real_log")] string RealLog,
    [property: JsonPropertyName("outcome")] string? Outcome,
    [property: JsonPropertyName("note")] string Note = "");

public sealed record SimRealDiffDto(
    [property: JsonPropertyName("max_deg")] double MaxDeg = 0,
    [property: JsonPropertyName("worst_joint")] string? WorstJoint = null,
    [property: JsonPropertyName("ticks")] int Ticks = 0,
    [property: JsonPropertyName("ok")] bool Ok = false);

public sealed record FidelityJointDto(
    [property: JsonPropertyName("name")] string Name = "",
    [property: JsonPropertyName("active")] bool Active = false,
    [property: JsonPropertyName("max_deg")] double MaxDeg = 0,
    [property: JsonPropertyName("rms_deg")] double RmsDeg = 0,
    [property: JsonPropertyName("bias_deg")] double BiasDeg = 0,
    [property: JsonPropertyName("sim_range_deg")] double SimRangeDeg = 0,
    [property: JsonPropertyName("real_range_deg")] double RealRangeDeg = 0,
    [property: JsonPropertyName("corr")] double Corr = 0,
    [property: JsonPropertyName("lag_ms")] double LagMs = 0,
    [property: JsonPropertyName("lag_rms_deg")] double LagRmsDeg = 0,
    [property: JsonPropertyName("cause")] string Cause = "");

public sealed record FidelityReplayDto(
    [property: JsonPropertyName("t")] List<double>? T = null,
    [property: JsonPropertyName("sim_q_deg")] List<double[]>? SimQDeg = null,
    [property: JsonPropertyName("real_q_deg")] List<double[]>? RealQDeg = null);

public sealed record MotionFidelityDto(
    [property: JsonPropertyName("score")] int Score = 0,
    [property: JsonPropertyName("grade")] string Grade = "",
    [property: JsonPropertyName("verdict")] string Verdict = "",
    [property: JsonPropertyName("shape_corr")] double ShapeCorr = 0,
    [property: JsonPropertyName("shape_score")] int ShapeScore = 0,
    [property: JsonPropertyName("amplitude_ratio")] double AmplitudeRatio = 0,
    [property: JsonPropertyName("amplitude_score")] int AmplitudeScore = 0,
    [property: JsonPropertyName("lag_ms")] double LagMs = 0,
    [property: JsonPropertyName("timing_score")] int TimingScore = 0,
    [property: JsonPropertyName("active_rms_deg")] double ActiveRmsDeg = 0,
    [property: JsonPropertyName("lag_adjusted_rms_deg")] double LagAdjustedRmsDeg = 0,
    [property: JsonPropertyName("passive_rms_deg")] double PassiveRmsDeg = 0,
    [property: JsonPropertyName("overall_rms_deg")] double OverallRmsDeg = 0,
    [property: JsonPropertyName("overall_max_deg")] double OverallMaxDeg = 0,
    [property: JsonPropertyName("active_joint_count")] int ActiveJointCount = 0,
    [property: JsonPropertyName("overlap_s")] double OverlapS = 0,
    [property: JsonPropertyName("top_joints")] List<FidelityJointDto>? TopJoints = null,
    [property: JsonPropertyName("replay")] FidelityReplayDto? Replay = null);

public sealed record BringupReportDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("stage")] string? Stage = null,
    [property: JsonPropertyName("posture")] string? Posture = null,
    [property: JsonPropertyName("outcome")] string? Outcome = null,
    [property: JsonPropertyName("tripped")] bool Tripped = false,
    [property: JsonPropertyName("next_stage")] string? NextStage = null,
    [property: JsonPropertyName("sim_real_diff")] SimRealDiffDto? SimRealDiff = null,
    [property: JsonPropertyName("sim_real_diff_error")] string? SimRealDiffError = null,
    [property: JsonPropertyName("fidelity")] MotionFidelityDto? Fidelity = null,
    [property: JsonPropertyName("record_error")] string? RecordError = null,
    [property: JsonPropertyName("measured_json_command")] string? MeasuredJsonCommand = null,
    [property: JsonPropertyName("summary_file")] string? SummaryFile = null,
    [property: JsonPropertyName("real_log")] string? RealLog = null,
    [property: JsonPropertyName("written_at")] string? WrittenAt = null,
    [property: JsonPropertyName("file")] string? File = null);

public sealed record BringupReportsDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("reports")] List<BringupReportDto>? Reports = null);

public sealed record UniteRunLogDto(
    [property: JsonPropertyName("file")] string File,
    [property: JsonPropertyName("name")] string Name,
    [property: JsonPropertyName("real")] bool Real = false);

public sealed record UniteRunsDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("logs")] List<UniteRunLogDto>? Logs = null);

// ------------------------------------------------------------------------------------------------ lying-flat tests

public sealed record SupineTestDto(
    [property: JsonPropertyName("joint")] string Joint,
    [property: JsonPropertyName("amplitude_deg")] double AmplitudeDeg,
    [property: JsonPropertyName("freq_hz")] double FreqHz,
    [property: JsonPropertyName("cycles")] int Cycles,
    [property: JsonPropertyName("why")] string Why,
    [property: JsonPropertyName("duration_s")] double DurationS,
    [property: JsonPropertyName("peak_speed_rad_s")] double PeakSpeedRadS);

public sealed record SupineLogDto(
    [property: JsonPropertyName("file")] string File,
    [property: JsonPropertyName("joint")] string? Joint = null,
    [property: JsonPropertyName("target")] string? Target = null,
    [property: JsonPropertyName("aborted")] string? Aborted = null,
    [property: JsonPropertyName("peak_track_err_deg")] double? PeakTrackErrDeg = null,
    [property: JsonPropertyName("recorded_at")] string? RecordedAt = null);

public sealed record SupineFitResultDto(
    [property: JsonPropertyName("joint")] string? Joint = null,
    [property: JsonPropertyName("rms_before_deg")] double RmsBeforeDeg = 0,
    [property: JsonPropertyName("rms_after_deg")] double RmsAfterDeg = 0,
    [property: JsonPropertyName("written")] bool Written = false);

public sealed record SupineFitStateDto(
    [property: JsonPropertyName("running")] bool Running = false,
    [property: JsonPropertyName("results")] List<SupineFitResultDto>? Results = null,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("write")] bool? Write = null);

public sealed record SupinePlanDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("tests")] List<SupineTestDto>? Tests = null,
    [property: JsonPropertyName("limits")] Dictionary<string, double>? Limits = null,
    [property: JsonPropertyName("confirm")] string? Confirm = null,
    [property: JsonPropertyName("logs")] List<SupineLogDto>? Logs = null,
    [property: JsonPropertyName("fit")] SupineFitStateDto? Fit = null,
    [property: JsonPropertyName("robot_connected")] bool RobotConnected = false);

public sealed record SupineRunRequest(
    [property: JsonPropertyName("target")] string Target,
    [property: JsonPropertyName("joints")] List<string> Joints,
    [property: JsonPropertyName("confirm_text")] string? ConfirmText = null);

public sealed record SupineFitRequest(
    [property: JsonPropertyName("logs")] List<string> Logs,
    [property: JsonPropertyName("write")] bool Write = false);

public sealed record SupineDiffRequest(
    [property: JsonPropertyName("log")] string Log,
    [property: JsonPropertyName("brain")] string? Brain = null);

public sealed record SupineDiffDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("joint")] string? Joint = null,
    [property: JsonPropertyName("max_deg")] double MaxDeg = 0,
    [property: JsonPropertyName("worst_joint")] string? WorstJoint = null,
    [property: JsonPropertyName("swept_rms_deg")] double SweptRmsDeg = 0,
    [property: JsonPropertyName("swept_max_deg")] double SweptMaxDeg = 0,
    [property: JsonPropertyName("ticks")] int Ticks = 0);

// ------------------------------------------------------------------------------------------------ on the stand

public sealed record JogRequest(
    [property: JsonPropertyName("joint")] string Joint,
    [property: JsonPropertyName("step_deg")] double StepDeg,
    [property: JsonPropertyName("target")] string Target,
    [property: JsonPropertyName("confirm")] bool Confirm = false);

public sealed record JogResultDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("error")] string? Error = null,
    [property: JsonPropertyName("needs_robot")] bool NeedsRobot = false,
    [property: JsonPropertyName("from_deg")] double? FromDeg = null,
    [property: JsonPropertyName("to_deg")] double? ToDeg = null);

public sealed record CameraStatusDto(
    [property: JsonPropertyName("ok")] bool Ok = false,
    [property: JsonPropertyName("connected")] bool Connected = false,
    [property: JsonPropertyName("stream_url")] string? StreamUrl = null,
    [property: JsonPropertyName("start_command")] string? StartCommand = null,
    [property: JsonPropertyName("probe_command")] string? ProbeCommand = null,
    [property: JsonPropertyName("twin")] string? Twin = null,
    [property: JsonPropertyName("note")] string? Note = null);

namespace PoRobotTrain.Shared.Contracts;

/// <summary>
/// #13: Request for natural-language robot banter and spoken status persona.
/// </summary>
public sealed record BanterRequest(
    string EventType,
    string Mood = "calm",
    float PeakMotorTempC = 35.0f,
    string? ActiveSkill = null);

public sealed record BanterResponse(
    string Utterance,
    string Source,
    bool FromCache,
    double LatencyMs);

/// <summary>
/// #14: Request for adaptive strategy &amp; robustness curriculum generation.
/// </summary>
public sealed record CurriculumGenerationRequest(
    string PolicyHash,
    string FailureSignature,
    float ComOffsetX = 0f,
    float ComOffsetY = 0f,
    float StabilityMargin = 0.85f);

public sealed record CurriculumScenarioDto(
    float PushAngleRad,
    float ImpulseNs,
    float FrictionScale,
    float EstimatedVulnerability,
    string Rationale);

public sealed record CurriculumGenerationResponse(
    IReadOnlyList<CurriculumScenarioDto> Scenarios,
    string Source,
    bool FromCache);

/// <summary>
/// #15: Behavioral cloning demonstration upload metadata for UNITE skill bootstrapping.
/// </summary>
public sealed record BcDemoUploadRequest(
    string SkillName,
    int FrameCount,
    int JointCount,
    double DurationMs,
    string DemoHash);

public sealed record BcDemoUploadResponse(
    string JobId,
    string Status,
    string Source,
    bool FromCache);

/// <summary>
/// #16: Multimodal VLM scene critic request for browser twin / UE5 checkpoint inspection.
/// </summary>
public sealed record SceneCriticRequest(
    string ImagePerceptualHash,
    string SceneName,
    float MinCapsuleClearanceMeters,
    bool FootContactOk = true);

public sealed record SceneCriticResponse(
    bool Passed,
    string Verdict,
    IReadOnlyList<string> Findings,
    string Source,
    bool FromCache);

/// <summary>
/// #19: Natural-language policy &amp; telemetry diagnostics copilot query.
/// </summary>
public sealed record DiagnosticsCopilotRequest(
    string Question,
    string? PolicyId = null,
    float? PeakMotorTempC = null,
    float? TrackingErrorRms = null);

public sealed record DiagnosticsCopilotResponse(
    string Summary,
    IReadOnlyList<string> TelemetryFacts,
    string Source,
    bool FromCache);

/// <summary>
/// #20: Sim-to-real reward &amp; UNITE policy_guard hyperparameter advisor request.
/// </summary>
public sealed record RewardAdvisorRequest(
    string PolicyId,
    IReadOnlyList<string> GuardFailureCodes,
    float MeanEpisodeReward,
    float ActionRatePenalty = 0.01f);

public sealed record RewardSuggestionDto(
    string Parameter,
    string SuggestedDelta,
    string Reason);

public sealed record RewardAdvisorResponse(
    IReadOnlyList<RewardSuggestionDto> Suggestions,
    string Source,
    bool FromCache);

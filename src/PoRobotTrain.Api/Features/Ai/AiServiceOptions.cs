namespace PoRobotTrain.Api.Features.Ai;

/// <summary>
/// Configuration for optional external LLM / multimodal REST APIs.
/// When <see cref="LlmEndpointUrl"/> is empty, all Part B services run cleanly on
/// deterministic local heuristics and caches without blocking gameplay or telemetry.
/// </summary>
public sealed class AiServiceOptions
{
    public const string SectionName = "AiServices";

    public string? LlmEndpointUrl { get; set; }
    public string? ApiKey { get; set; }
    public string ModelName { get; set; } = "gpt-4o-mini";
    public int BanterTimeoutMs { get; set; } = 1200;
    public int CurriculumTimeoutMs { get; set; } = 5000;
    public int SceneCriticMinIntervalMs { get; set; } = 1000;
}

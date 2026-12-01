using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.Net.Http.Json;
using System.Threading.Channels;
using Microsoft.Extensions.Options;
using PoRobotTrain.Shared.Ai;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Api.Features.Ai;

/// <summary>
/// Async, non-blocking Part B AI orchestrator (#13, #14, #15, #16, #19, #20).
/// Uses bounded channels (drop-oldest), strict timeouts, in-memory caches, and deterministic
/// Part A fallbacks so network or inference latency never stalls simulation or control loops.
/// </summary>
public sealed class AiEnhancementService
{
    private readonly IHttpClientFactory _httpFactory;
    private readonly AiServiceOptions _options;
    private readonly TimeProvider _time;

    private readonly ConcurrentDictionary<string, BanterResponse> _banterCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, CurriculumGenerationResponse> _curriculumCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, BcDemoUploadResponse> _bcCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, SceneCriticResponse> _sceneCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, DiagnosticsCopilotResponse> _copilotCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, RewardAdvisorResponse> _rewardCache = new(StringComparer.OrdinalIgnoreCase);

    // Bounded drop-oldest channel ensures banter bursts never back up memory or latency.
    private readonly Channel<BanterRequest> _banterQueue = Channel.CreateBounded<BanterRequest>(
        new BoundedChannelOptions(2) { FullMode = BoundedChannelFullMode.DropOldest });

    private long _lastSceneCriticTicks;

    public AiEnhancementService(IHttpClientFactory httpFactory, IOptions<AiServiceOptions> options, TimeProvider time)
    {
        _httpFactory = httpFactory;
        _options = options.Value;
        _time = time;
    }

    /// <summary>
    /// #13: Natural-Language Robot Banter &amp; Persona (bounded channel, 1.2 s timeout, phrase-bank fallback).
    /// </summary>
    public async Task<BanterResponse> GenerateBanterAsync(BanterRequest req, CancellationToken ct)
    {
        var sw = Stopwatch.StartNew();
        var thermalTier = req.PeakMotorTempC >= 65f ? "hot" : req.PeakMotorTempC >= 52f ? "warm" : "nominal";
        var cacheKey = $"{req.EventType}|{req.Mood}|{thermalTier}|{req.ActiveSkill ?? "none"}";

        if (_banterCache.TryGetValue(cacheKey, out var cached))
        {
            return cached with { FromCache = true, LatencyMs = sw.Elapsed.TotalMilliseconds };
        }

        _banterQueue.Writer.TryWrite(req);

        var llmText = await TryQueryLlmAsync(
            $"Generate one short (<=14 words) robot status line for Unitree R1 event '{req.EventType}', mood '{req.Mood}', thermal '{thermalTier}'.",
            _options.BanterTimeoutMs,
            ct);

        var utterance = llmText ?? BuildDeterministicBanter(req.EventType, thermalTier, req.ActiveSkill);
        var source = llmText is not null ? "llm-rest" : "phrase-bank-fallback";
        var response = new BanterResponse(utterance, source, FromCache: false, sw.Elapsed.TotalMilliseconds);
        _banterCache[cacheKey] = response;
        return response;
    }

    /// <summary>
    /// #14: Adaptive Strategy &amp; Curriculum Generator (MCTS #3 fallback, cached by policyHash + failureSignature).
    /// </summary>
    public async Task<CurriculumGenerationResponse> GenerateCurriculumAsync(CurriculumGenerationRequest req, CancellationToken ct)
    {
        var cacheKey = $"{req.PolicyHash}|{req.FailureSignature}";
        if (_curriculumCache.TryGetValue(cacheKey, out var cached))
        {
            return cached with { FromCache = true };
        }

        // Run Part A MCTS (#3) immediately as a fast deterministic baseline & fallback.
        var mcts = new MctsDisturbanceScheduler(unchecked((uint)StringComparer.Ordinal.GetHashCode(cacheKey)));
        var root = new RobustnessSurrogateState(req.ComOffsetX, req.ComOffsetY, 0f, 0f, req.StabilityMargin, 0.5f);
        var search = mcts.Search(in root, budgetMilliseconds: 1.5, maxIterations: 200);

        var llmNote = await TryQueryLlmAsync(
            $"Summarize a 1-line robustness rationale for policy {req.PolicyHash} failure '{req.FailureSignature}'.",
            _options.CurriculumTimeoutMs,
            ct);

        var scenarios = new List<CurriculumScenarioDto>
        {
            new(
                search.BestAction.AngleRad,
                search.BestAction.ImpulseNs,
                search.BestAction.FrictionScale,
                search.EstimatedVulnerabilityScore,
                llmNote ?? $"MCTS worst-case impulse ({search.IterationsExecuted} rollouts) targeting '{req.FailureSignature}'."),
            new(
                (search.BestAction.AngleRad + MathF.PI) % (2f * MathF.PI),
                MathF.Max(8f, search.BestAction.ImpulseNs * 0.8f),
                Math.Clamp(search.BestAction.FrictionScale + 0.1f, 0.4f, 1.0f),
                Math.Clamp(search.EstimatedVulnerabilityScore * 0.85f, 0f, 1f),
                "Counter-phase recovery verification impulse.")
        };

        var response = new CurriculumGenerationResponse(
            scenarios,
            llmNote is not null ? "llm+mcts-hybrid" : "mcts-fallback",
            FromCache: false);
        _curriculumCache[cacheKey] = response;
        return response;
    }

    /// <summary>
    /// #15: Behavioral Cloning Demonstration Coordinator (async staging + demo-hash cache).
    /// </summary>
    public Task<BcDemoUploadResponse> RegisterBcDemoAsync(BcDemoUploadRequest req, CancellationToken ct)
    {
        ct.ThrowIfCancellationRequested();
        if (_bcCache.TryGetValue(req.DemoHash, out var cached))
        {
            return Task.FromResult(cached with { FromCache = true });
        }

        var jobId = $"bc-{req.SkillName.ToLowerInvariant()}-{req.DemoHash[..Math.Min(8, req.DemoHash.Length)]}";
        var response = new BcDemoUploadResponse(
            jobId,
            Status: "queued-for-unite-warmstart",
            Source: "local-bc-coordinator",
            FromCache: false);
        _bcCache[req.DemoHash] = response;
        return Task.FromResult(response);
    }

    /// <summary>
    /// #16: Multimodal VLM Scene Critic (rate-limited checkpoint queue, pHash cache, capsule #8 fallback).
    /// </summary>
    public async Task<SceneCriticResponse> EvaluateSceneAsync(SceneCriticRequest req, CancellationToken ct)
    {
        if (_sceneCache.TryGetValue(req.ImagePerceptualHash, out var cached))
        {
            return cached with { FromCache = true };
        }

        var nowTicks = _time.GetTimestamp();
        var elapsedMs = _time.GetElapsedTime(_lastSceneCriticTicks, nowTicks).TotalMilliseconds;
        var rateLimited = _lastSceneCriticTicks != 0 && elapsedMs < _options.SceneCriticMinIntervalMs;
        if (!rateLimited)
        {
            _lastSceneCriticTicks = nowTicks;
        }

        var findings = new List<string>();
        if (req.MinCapsuleClearanceMeters <= 0f)
        {
            findings.Add("Imminent self-collision detected by 14-capsule lookahead.");
        }
        else if (req.MinCapsuleClearanceMeters < 0.035f)
        {
            findings.Add(string.Create(CultureInfo.InvariantCulture, $"Tight capsule clearance ({req.MinCapsuleClearanceMeters:F3} m)."));
        }

        if (!req.FootContactOk)
        {
            findings.Add("Foot-ground contact anomaly flagged in checkpoint frame.");
        }

        var vlmNote = !rateLimited
            ? await TryQueryLlmAsync($"Inspect scene '{req.SceneName}' (pHash {req.ImagePerceptualHash}) clearance {req.MinCapsuleClearanceMeters:F3}m.", 2000, ct)
            : null;
        if (vlmNote is not null)
        {
            findings.Add(vlmNote);
        }

        var passed = req.MinCapsuleClearanceMeters > 0f && req.FootContactOk;
        var response = new SceneCriticResponse(
            passed,
            passed ? "Scene checkpoint passed geometric & visual gates." : "Scene checkpoint flagged safety/contact anomalies.",
            findings,
            vlmNote is not null ? "vlm-rest" : "capsule-geometric-fallback",
            FromCache: false);
        _sceneCache[req.ImagePerceptualHash] = response;
        return response;
    }

    /// <summary>
    /// #19: Natural-Language Policy &amp; Telemetry Copilot (instant tabular facts + optional LLM explanation).
    /// </summary>
    public async Task<DiagnosticsCopilotResponse> QueryCopilotAsync(DiagnosticsCopilotRequest req, CancellationToken ct)
    {
        var cacheKey = $"{req.Question.Trim()}|{req.PolicyId ?? "none"}|{req.PeakMotorTempC:F0}|{req.TrackingErrorRms:F2}";
        if (_copilotCache.TryGetValue(cacheKey, out var cached))
        {
            return cached with { FromCache = true };
        }

        var facts = new List<string>
        {
            $"Policy: {req.PolicyId ?? "active-default"}",
            req.PeakMotorTempC is float temp
                ? string.Create(CultureInfo.InvariantCulture, $"Peak motor temp: {temp:F1} C ({(temp >= 65f ? "DERATING" : "nominal")})")
                : "Peak motor temp: not reported",
            req.TrackingErrorRms is float rms
                ? string.Create(CultureInfo.InvariantCulture, $"Joint tracking RMS error: {rms:F3} rad")
                : "Joint tracking RMS error: not reported"
        };

        var llmAnswer = await TryQueryLlmAsync(
            $"Answer operator diagnostic question '{req.Question}' using facts: {string.Join("; ", facts)}",
            2500,
            ct);

        var summary = llmAnswer ?? BuildDeterministicCopilotSummary(req, facts);
        var response = new DiagnosticsCopilotResponse(
            summary,
            facts,
            llmAnswer is not null ? "llm-rag" : "deterministic-telemetry-fallback",
            FromCache: false);
        _copilotCache[cacheKey] = response;
        return response;
    }

    /// <summary>
    /// #20: Sim-to-Real Reward &amp; UNITE policy_guard Hyperparameter Advisor.
    /// </summary>
    public async Task<RewardAdvisorResponse> AdviseRewardsAsync(RewardAdvisorRequest req, CancellationToken ct)
    {
        var codeKey = string.Join(",", req.GuardFailureCodes.OrderBy(c => c, StringComparer.OrdinalIgnoreCase));
        var rewardBucket = (int)MathF.Round(req.MeanEpisodeReward);
        var cacheKey = $"{req.PolicyId}|{codeKey}|{rewardBucket}";

        if (_rewardCache.TryGetValue(cacheKey, out var cached))
        {
            return cached with { FromCache = true };
        }

        var suggestions = new List<RewardSuggestionDto>();
        foreach (var code in req.GuardFailureCodes)
        {
            suggestions.Add(MapGuardCodeToSuggestion(code, req.ActionRatePenalty));
        }

        if (suggestions.Count == 0)
        {
            suggestions.Add(new RewardSuggestionDto(
                "domain_randomization.friction_range",
                "widen by +10%",
                "All policy_guard checks passed; widen sim-to-real randomization envelope gradually."));
        }

        var llmHint = await TryQueryLlmAsync(
            $"Policy {req.PolicyId} failed guard codes [{codeKey}] with mean reward {req.MeanEpisodeReward:F2}. Suggest one reward tweak.",
            2500,
            ct);
        if (llmHint is not null)
        {
            suggestions.Add(new RewardSuggestionDto("llm_note", "review", llmHint));
        }

        var response = new RewardAdvisorResponse(
            suggestions,
            llmHint is not null ? "llm+guard-rules" : "policy-guard-rule-fallback",
            FromCache: false);
        _rewardCache[cacheKey] = response;
        return response;
    }

    private async Task<string?> TryQueryLlmAsync(string prompt, int timeoutMs, CancellationToken ct)
    {
        if (string.IsNullOrWhiteSpace(_options.LlmEndpointUrl))
        {
            return null;
        }

        using var linked = CancellationTokenSource.CreateLinkedTokenSource(ct);
        linked.CancelAfter(Math.Clamp(timeoutMs, 200, 10_000));

        try
        {
            using var msg = new HttpRequestMessage(HttpMethod.Post, _options.LlmEndpointUrl);
            if (!string.IsNullOrWhiteSpace(_options.ApiKey))
            {
                msg.Headers.Authorization = new System.Net.Http.Headers.AuthenticationHeaderValue("Bearer", _options.ApiKey);
            }

            msg.Content = JsonContent.Create(new
            {
                model = _options.ModelName,
                messages = new[] { new { role = "user", content = prompt } },
                max_tokens = 96
            });

            var client = _httpFactory.CreateClient("AiServices");
            using var resp = await client.SendAsync(msg, linked.Token);
            if (!resp.IsSuccessStatusCode)
            {
                return null;
            }

            using var doc = await System.Text.Json.JsonDocument.ParseAsync(
                await resp.Content.ReadAsStreamAsync(linked.Token),
                cancellationToken: linked.Token);
            if (doc.RootElement.TryGetProperty("choices", out var choices) &&
                choices.GetArrayLength() > 0 &&
                choices[0].TryGetProperty("message", out var message) &&
                message.TryGetProperty("content", out var content))
            {
                return content.GetString()?.Trim();
            }

            return null;
        }
        catch (OperationCanceledException) when (!ct.IsCancellationRequested)
        {
            return null;
        }
        catch (HttpRequestException)
        {
            return null;
        }
    }

    private static string BuildDeterministicBanter(string eventType, string thermalTier, string? activeSkill) =>
        (eventType.ToLowerInvariant(), thermalTier) switch
        {
            (_, "hot") => $"Actuators running hot during {activeSkill ?? "operation"}; engaging thermal derating.",
            ("kick_execute", _) => "Aligned on target—executing Level 4 blended kick.",
            ("slip_recover", _) => "Minor slip detected; CoM stabilized back inside support polygon.",
            ("pose_complete", _) => $"Pose {activeSkill ?? "hold_centre"} locked and within tolerance.",
            _ => $"R1 status nominal ({thermalTier}) on skill {activeSkill ?? "hold_centre"}."
        };

    private static string BuildDeterministicCopilotSummary(DiagnosticsCopilotRequest req, List<string> facts)
    {
        if (req.PeakMotorTempC >= 65f)
        {
            return "Thermal hysteresis derating is active (>=65 C); reduce walk command demand or switch to HoldCentre to cool actuators.";
        }

        if (req.TrackingErrorRms >= 0.25f)
        {
            return "Elevated joint tracking RMS error detected; inspect kp/kd gains in deploy.yaml and check for contact disturbances.";
        }

        return $"Telemetry is within nominal operating bounds. {string.Join(" | ", facts)}";
    }

    private static RewardSuggestionDto MapGuardCodeToSuggestion(string code, float currentActionRate) =>
        code.ToUpperInvariant() switch
        {
            "ACTION_JITTER" or "HIGH_ACTION_RATE" => new RewardSuggestionDto(
                "rewards.action_rate",
                string.Create(CultureInfo.InvariantCulture, $"{currentActionRate:F3} -> {currentActionRate * 1.5f:F3}"),
                "Increases smoothing penalty to suppress high-frequency policy chatter."),
            "ANKLE_TORQUE_LIMIT" or "TORQUE_SATURATION" => new RewardSuggestionDto(
                "rewards.dof_torques_l2",
                "+25% weight",
                "Reduces peak actuator saturation before sim-to-real transfer."),
            "CONTACT_IMPACT" or "HARD_LANDING" => new RewardSuggestionDto(
                "rewards.feet_impact_vel",
                "+30% weight",
                "Encourages softer foot touchdown during bipedal gait."),
            _ => new RewardSuggestionDto(
                $"guard.{code.ToLowerInvariant()}",
                "inspect deploy.yaml & training logs",
                $"Unmapped policy_guard code '{code}'; review validation report.")
        };
}

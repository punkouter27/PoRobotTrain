using System.Net.Http.Json;
using System.Text.Json.Serialization.Metadata;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

public sealed class RobotApiClient(HttpClient http)
{
    public Task<RobotStatusDto?> GetStatusAsync(CancellationToken ct = default) =>
        http.GetFromJsonAsync("/api/robot/status", RobotJsonContext.Default.RobotStatusDto, ct);

    public Task<DiagSnapshotDto?> GetDiagAsync(CancellationToken ct = default) =>
        http.GetFromJsonAsync("/api/diag", RobotJsonContext.Default.DiagSnapshotDto, ct);

    public Task<CommandResultDto> PreviewAsync(PreviewRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/preview", req, RobotJsonContext.Default.PreviewRequest, ct);

    public Task<CommandResultDto> CheckAsync(BehaviourParamsDto req, CancellationToken ct = default) =>
        PostAsync("/api/robot/check", req, RobotJsonContext.Default.BehaviourParamsDto, ct);

    public Task<CommandResultDto> MonitorAsync(bool practice = false, CancellationToken ct = default) =>
        PostAsync("/api/robot/monitor", new ActionModeRequest(practice), RobotJsonContext.Default.ActionModeRequest, ct);

    public Task<CommandResultDto> SnapshotAsync(bool practice = false, CancellationToken ct = default) =>
        PostAsync("/api/robot/snapshot", new ActionModeRequest(practice), RobotJsonContext.Default.ActionModeRequest, ct);

    public Task<CommandResultDto> MoveJointAsync(MoveJointRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/move-joint", req, RobotJsonContext.Default.MoveJointRequest, ct);

    public Task<CommandResultDto> RunAsync(RunRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/run", req, RobotJsonContext.Default.RunRequest, ct);

    public Task<CommandResultDto> StopAsync(CancellationToken ct = default) =>
        PostAsync("/api/robot/stop", new EmptyBody(), RobotJsonContext.Default.EmptyBody, ct);

    // ---- voice intent, robustness explorer, walk sandbox (docs/service_api.md)
    public async Task<AssistantInterpretResponse?> InterpretAsync(AssistantInterpretRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("/api/robot/assistant/interpret", req, RobotJsonContext.Default.AssistantInterpretRequest, ct);
        return resp.IsSuccessStatusCode
            ? await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.AssistantInterpretResponse, ct)
            : null;
    }

    /// <summary>Latest sweep report, or null when the API/service is unreachable (HTTP error).</summary>
    public async Task<(RobustnessReportDto? Report, string? Error)> GetRobustnessAsync(CancellationToken ct = default)
    {
        using var resp = await http.GetAsync("/api/robot/robustness", ct);
        if (!resp.IsSuccessStatusCode)
        {
            return (null, await ProblemTextAsync(resp, ct));
        }
        return (await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.RobustnessReportDto, ct), null);
    }

    public Task<CommandResultDto> RunRobustnessAsync(bool quick, CancellationToken ct = default) =>
        PostAsync("/api/robot/robustness/run", new RobustnessRunRequest(quick), RobotJsonContext.Default.RobustnessRunRequest, ct);

    public async Task<(WalkStateDto? State, string? Error)> GetWalkStateAsync(CancellationToken ct = default)
    {
        using var resp = await http.GetAsync("/api/robot/walk/state", ct);
        if (!resp.IsSuccessStatusCode)
        {
            return (null, await ProblemTextAsync(resp, ct));
        }
        return (await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.WalkStateDto, ct), null);
    }

    /// <summary>Train + export + validate a head skill on the PC running the behaviour service ("all" trains every skill).</summary>
    public Task<CommandResultDto> TrainSkillAsync(string skill, int? iters = null, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/train", new TrainSkillRequest(skill, iters), RobotJsonContext.Default.TrainSkillRequest, ct);

    public Task<CommandResultDto> ActivateSkillAsync(string skill, int version, bool replaceProven = false, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/activate", new ActivateSkillRequest(skill, version, replaceProven), RobotJsonContext.Default.ActivateSkillRequest, ct);

    /// <summary>Gate 3 (docs/prd.md E2): the owner marks a session stand-proven.</summary>
    public Task<CommandResultDto> VerifySkillAsync(VerifySkillRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/verify", req, RobotJsonContext.Default.VerifySkillRequest, ct);

    /// <summary>Gate 3: the owner rejects a session (reason required); it goes back to "virtual passed".</summary>
    public Task<CommandResultDto> RejectSkillAsync(RejectSkillRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/reject", req, RobotJsonContext.Default.RejectSkillRequest, ct);

    /// <summary>Copy the active version to the robot (no motion).</summary>
    public Task<CommandResultDto> PushSkillAsync(string skill, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/push", new SkillRequest(skill), RobotJsonContext.Default.SkillRequest, ct);

    /// <summary>Publish the active UNITE version to the UNITE brain store (PoPunkouterSoftware, R44) so other apps can use it.</summary>
    public Task<CommandResultDto> ShareSkillAsync(string skill, CancellationToken ct = default) =>
        PostAsync("/api/robot/skills/share", new SkillRequest(skill), RobotJsonContext.Default.SkillRequest, ct);

    /// <summary>Ask the Unreal scenario lab to play a skill (simulation only).</summary>
    public async Task<LabPlayResultDto> LabPlayAsync(string skill, double size, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("/api/robot/lab/play", new LabPlayRequest(skill, size), RobotJsonContext.Default.LabPlayRequest, ct);
        try
        {
            return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.LabPlayResultDto, ct) ?? new LabPlayResultDto(false, "empty reply");
        }
        catch (System.Text.Json.JsonException)
        {
            return new LabPlayResultDto(false, $"HTTP {(int)resp.StatusCode}");
        }
    }

    public async Task<SkillDetailDto?> GetSkillDetailAsync(string skill, int? version, CancellationToken ct = default)
    {
        var url = $"/api/robot/skills/detail?id={Uri.EscapeDataString(skill)}" + (version is int v ? $"&version={v}" : string.Empty);
        using var resp = await http.GetAsync(url, ct);
        return resp.IsSuccessStatusCode ? await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.SkillDetailDto, ct) : null;
    }

    public Task<CommandResultDto> WalkStartAsync(WalkStartRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/start", req, RobotJsonContext.Default.WalkStartRequest, ct);

    public Task<CommandResultDto> WalkResetAsync(CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/reset", new EmptyBody(), RobotJsonContext.Default.EmptyBody, ct);

    public Task<CommandResultDto> WalkStopAsync(CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/stop", new EmptyBody(), RobotJsonContext.Default.EmptyBody, ct);

    // ---- simulation features in the walk sandbox (docs/sim_features.md)
    public Task<CommandResultDto> WalkThrowAsync(WalkThrowRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/throw", req, RobotJsonContext.Default.WalkThrowRequest, ct);

    public Task<CommandResultDto> WalkReplayAsync(WalkReplayRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/replay", req, RobotJsonContext.Default.WalkReplayRequest, ct);

    public Task<CommandResultDto> WalkFilterAsync(WalkFilterRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/filter", req, RobotJsonContext.Default.WalkFilterRequest, ct);

    public Task<CommandResultDto> WalkScenarioAsync(WalkScenarioRequest req, CancellationToken ct = default) =>
        PostAsync("/api/robot/walk/scenario", req, RobotJsonContext.Default.WalkScenarioRequest, ct);

    private static async Task<string> ProblemTextAsync(HttpResponseMessage resp, CancellationToken ct)
    {
        try
        {
            using var doc = System.Text.Json.JsonDocument.Parse(await resp.Content.ReadAsStringAsync(ct));
            if (doc.RootElement.TryGetProperty("detail", out var d) && d.ValueKind == System.Text.Json.JsonValueKind.String)
            {
                return d.GetString()!;
            }
        }
        catch (System.Text.Json.JsonException)
        {
            // not problem+json
        }
        return $"HTTP {(int)resp.StatusCode} ({resp.ReasonPhrase})";
    }

    private async Task<CommandResultDto> PostAsync<T>(string url, T body, JsonTypeInfo<T> jsonType, CancellationToken ct)
    {
        using var resp = await http.PostAsJsonAsync(url, body, jsonType, ct);
        try
        {
            var res = await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.CommandResultDto, ct);
            if (res is not null)
            {
                return res;
            }
        }
        catch (System.Text.Json.JsonException)
        {
            // Fall back to HTTP status when upstream returned RFC 7807 problem+json
        }

        return new CommandResultDto(resp.IsSuccessStatusCode, resp.IsSuccessStatusCode ? null : $"HTTP {(int)resp.StatusCode} ({resp.ReasonPhrase})");
    }
}

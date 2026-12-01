using System.Net.Http.Json;
using System.Text.Json;
using System.Text.Json.Serialization.Metadata;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>Unified client for all /api/robot/* and /api/diag endpoints on the .NET API.</summary>
public sealed class RobotApiClient(HttpClient http)
{
    private static RobotJsonContext Ctx => RobotJsonContext.Default;

    public Task<RobotStatusDto?> GetStatusAsync(CancellationToken ct = default) =>
        http.GetFromJsonAsync("/api/robot/status", Ctx.RobotStatusDto, ct);

    public Task<DiagSnapshotDto?> GetDiagAsync(CancellationToken ct = default) =>
        http.GetFromJsonAsync("/api/diag", Ctx.DiagSnapshotDto, ct);

    public Task<CommandResultDto> PreviewAsync(PreviewRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/preview", req, Ctx.PreviewRequest, ct);

    public Task<CommandResultDto> CheckAsync(BehaviourParamsDto req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/check", req, Ctx.BehaviourParamsDto, ct);

    public Task<CommandResultDto> MonitorAsync(bool practice = false, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/monitor", new ActionModeRequest(practice), Ctx.ActionModeRequest, ct);

    public Task<CommandResultDto> SnapshotAsync(bool practice = false, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/snapshot", new ActionModeRequest(practice), Ctx.ActionModeRequest, ct);

    public Task<CommandResultDto> MoveJointAsync(MoveJointRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/move-joint", req, Ctx.MoveJointRequest, ct);

    public Task<CommandResultDto> RunAsync(RunRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/run", req, Ctx.RunRequest, ct);

    public Task<CommandResultDto> StopAsync(CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/stop", new EmptyBody(), Ctx.EmptyBody, ct);

    // ---- voice intent, robustness explorer, walk sandbox (docs/service_api.md)
    public async Task<AssistantInterpretResponse?> InterpretAsync(AssistantInterpretRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("/api/robot/assistant/interpret", req, Ctx.AssistantInterpretRequest, ct);
        return resp.IsSuccessStatusCode
            ? await resp.Content.ReadFromJsonAsync(Ctx.AssistantInterpretResponse, ct)
            : null;
    }

    public Task<(RobustnessReportDto? Report, string? Error)> GetRobustnessAsync(CancellationToken ct = default) =>
        GetAsync("robustness", Ctx.RobustnessReportDto, ct);

    public Task<CommandResultDto> RunRobustnessAsync(bool quick, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/robustness/run", new RobustnessRunRequest(quick), Ctx.RobustnessRunRequest, ct);

    public Task<(WalkStateDto? State, string? Error)> GetWalkStateAsync(CancellationToken ct = default) =>
        GetAsync("walk/state", Ctx.WalkStateDto, ct);

    // ---- trained head skills (docs/head_skills.md)
    public Task<CommandResultDto> TrainSkillAsync(string skill, int? iters = null, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/train", new TrainSkillRequest(skill, iters), Ctx.TrainSkillRequest, ct);

    public Task<CommandResultDto> ActivateSkillAsync(string skill, int version, bool replaceProven = false, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/activate", new ActivateSkillRequest(skill, version, replaceProven), Ctx.ActivateSkillRequest, ct);

    public Task<CommandResultDto> VerifySkillAsync(VerifySkillRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/verify", req, Ctx.VerifySkillRequest, ct);

    public Task<CommandResultDto> RejectSkillAsync(RejectSkillRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/reject", req, Ctx.RejectSkillRequest, ct);

    public Task<CommandResultDto> PushSkillAsync(string skill, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/push", new SkillRequest(skill), Ctx.SkillRequest, ct);

    public Task<CommandResultDto> ShareSkillAsync(string skill, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/skills/share", new SkillRequest(skill), Ctx.SkillRequest, ct);

    public async Task<LabPlayResultDto> LabPlayAsync(string skill, double size, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("/api/robot/lab/play", new LabPlayRequest(skill, size), Ctx.LabPlayRequest, ct);
        try
        {
            return await resp.Content.ReadFromJsonAsync(Ctx.LabPlayResultDto, ct) ?? new LabPlayResultDto(false, "empty reply");
        }
        catch (JsonException)
        {
            return new LabPlayResultDto(false, $"HTTP {(int)resp.StatusCode}");
        }
    }

    public async Task<SkillDetailDto?> GetSkillDetailAsync(string skill, int? version, CancellationToken ct = default)
    {
        var url = $"/api/robot/skills/detail?id={Uri.EscapeDataString(skill)}" + (version is int v ? $"&version={v}" : string.Empty);
        using var resp = await http.GetAsync(url, ct);
        return resp.IsSuccessStatusCode ? await resp.Content.ReadFromJsonAsync(Ctx.SkillDetailDto, ct) : null;
    }

    // ---- walk sandbox & simulation features
    public Task<CommandResultDto> WalkStartAsync(WalkStartRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/start", req, Ctx.WalkStartRequest, ct);

    public Task<CommandResultDto> WalkResetAsync(CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/reset", new EmptyBody(), Ctx.EmptyBody, ct);

    public Task<CommandResultDto> WalkStopAsync(CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/stop", new EmptyBody(), Ctx.EmptyBody, ct);

    public Task<CommandResultDto> WalkThrowAsync(WalkThrowRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/throw", req, Ctx.WalkThrowRequest, ct);

    public Task<CommandResultDto> WalkReplayAsync(WalkReplayRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/replay", req, Ctx.WalkReplayRequest, ct);

    public Task<CommandResultDto> WalkFilterAsync(WalkFilterRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/filter", req, Ctx.WalkFilterRequest, ct);

    public Task<CommandResultDto> WalkScenarioAsync(WalkScenarioRequest req, CancellationToken ct = default) =>
        PostCommandAsync("/api/robot/walk/scenario", req, Ctx.WalkScenarioRequest, ct);

    // ---- operator console generic & shortcut endpoints (docs/service_api.md sections 4-7)
    public async Task<(T? Value, string? Error)> GetAsync<T>(string path, JsonTypeInfo<T> type, CancellationToken ct = default)
    {
        try
        {
            using var resp = await http.GetAsync("/api/robot/" + path, ct);
            var (value, error) = await ReadAsync(resp, type, ct);
            return resp.IsSuccessStatusCode ? (value, error) : (default, error);
        }
        catch (HttpRequestException ex)
        {
            return (default, ex.Message);
        }
    }

    public async Task<(TRes? Value, string? Error)> PostAsync<TReq, TRes>(string path, TReq body, JsonTypeInfo<TReq> reqType,
        JsonTypeInfo<TRes> resType, CancellationToken ct = default)
    {
        try
        {
            using var resp = await http.PostAsJsonAsync("/api/robot/" + path, body, reqType, ct);
            return await ReadAsync(resp, resType, ct);
        }
        catch (HttpRequestException ex)
        {
            return (default, ex.Message);
        }
    }

    public async Task<(string? Text, string? Error)> GetTextAsync(string path, CancellationToken ct = default)
    {
        try
        {
            using var resp = await http.GetAsync("/api/robot/" + path, ct);
            var text = await resp.Content.ReadAsStringAsync(ct);
            return resp.IsSuccessStatusCode ? (text, null) : (null, $"HTTP {(int)resp.StatusCode} ({resp.ReasonPhrase})");
        }
        catch (HttpRequestException ex)
        {
            return (null, ex.Message);
        }
    }

    public Task<(DiagnosticsReportDto? Value, string? Error)> RunDiagnosticsAsync() =>
        PostAsync("diagnostics/run", new EmptyBody(), Ctx.EmptyBody, Ctx.DiagnosticsReportDto);

    public Task<(DiagnosticsHistoryDto? Value, string? Error)> DiagnosticsAsync(int limit = 20) =>
        GetAsync($"diagnostics?limit={limit}", Ctx.DiagnosticsHistoryDto);

    public Task<(EstopResultDto? Value, string? Error)> EstopAsync() =>
        PostAsync("estop", new EmptyBody(), Ctx.EmptyBody, Ctx.EstopResultDto);

    public Task<(ChatResponseDto? Value, string? Error)> ChatAsync(ChatRequest req) =>
        PostAsync("assistant/chat", req, Ctx.ChatRequest, Ctx.ChatResponseDto);

    public Task<(DocsDto? Value, string? Error)> DocsAsync() => GetAsync("docs", Ctx.DocsDto);

    public Task<(DocTextDto? Value, string? Error)> DocAsync(string name) =>
        GetAsync("docs/" + Uri.EscapeDataString(name), Ctx.DocTextDto);

    public Task<(PosesDto? Value, string? Error)> PosesAsync() => GetAsync("poses", Ctx.PosesDto);

    public Task<(MotionResultDto? Value, string? Error)> PreviewPoseAsync(string name, string target) =>
        PostAsync("poses/preview", new NameTargetRequest(name, target), Ctx.NameTargetRequest, Ctx.MotionResultDto);

    public Task<(ScenariosDto? Value, string? Error)> ScenariosAsync() => GetAsync("scenarios", Ctx.ScenariosDto);

    public Task<(DuelResponseDto? Value, string? Error)> DuelAsync(DuelRequest req) =>
        PostAsync("skills/duel", req, Ctx.DuelRequest, Ctx.DuelResponseDto);

    public Task<(RunsDto? Value, string? Error)> RunsAsync() => GetAsync("runs", Ctx.RunsDto);

    public Task<(GapResultDto? Value, string? Error)> GapAsync(GapRequest req) =>
        PostAsync("gap", req, Ctx.GapRequest, Ctx.GapResultDto);

    public Task<(MontageDto? Value, string? Error)> MontageAsync(string skill) =>
        GetAsync("skills/montage?skill=" + Uri.EscapeDataString(skill), Ctx.MontageDto);

    public Task<(TaughtPosesDto? Value, string? Error)> TaughtPosesAsync() => GetAsync("poses", Ctx.TaughtPosesDto);

    public Task<(TaughtPoseResultDto? Value, string? Error)> SaveTaughtPoseAsync(TaughtPoseRequest req) =>
        PostAsync("poses", req, Ctx.TaughtPoseRequest, Ctx.TaughtPoseResultDto);

    public Task<(CommandResultDto? Value, string? Error)> DeleteTaughtPoseAsync(TaughtPoseDto pose) =>
        PostAsync("poses/delete", new TaughtPoseDeleteRequest(pose.Id!.Value), Ctx.TaughtPoseDeleteRequest, Ctx.CommandResultDto);

    private static async Task<(T? Value, string? Error)> ReadAsync<T>(HttpResponseMessage resp, JsonTypeInfo<T> type, CancellationToken ct)
    {
        var text = await resp.Content.ReadAsStringAsync(ct);
        string? error = null;
        try
        {
            using var doc = JsonDocument.Parse(text);
            var root = doc.RootElement;
            if (root.ValueKind == JsonValueKind.Object)
            {
                if (root.TryGetProperty("error", out var e) && e.ValueKind == JsonValueKind.String)
                {
                    error = e.GetString();
                }
                else if (!resp.IsSuccessStatusCode && root.TryGetProperty("detail", out var d) && d.ValueKind == JsonValueKind.String)
                {
                    error = d.GetString();
                }
                else if (!resp.IsSuccessStatusCode && root.TryGetProperty("title", out var t) && t.ValueKind == JsonValueKind.String)
                {
                    error = t.GetString();
                }
            }
        }
        catch (JsonException)
        {
            return (default, $"HTTP {(int)resp.StatusCode} ({resp.ReasonPhrase})");
        }
        if (!resp.IsSuccessStatusCode)
        {
            error ??= $"HTTP {(int)resp.StatusCode} ({resp.ReasonPhrase})";
        }
        T? value = default;
        try
        {
            value = JsonSerializer.Deserialize(text, type);
        }
        catch (JsonException)
        {
            // problem+json or an unexpected shape: the error string is what matters
        }
        return (value, error);
    }

    private async Task<CommandResultDto> PostCommandAsync<T>(string url, T body, JsonTypeInfo<T> jsonType, CancellationToken ct)
    {
        using var resp = await http.PostAsJsonAsync(url, body, jsonType, ct);
        var (res, error) = await ReadAsync(resp, Ctx.CommandResultDto, ct);
        return res ?? new CommandResultDto(resp.IsSuccessStatusCode, resp.IsSuccessStatusCode ? null : error);
    }
}

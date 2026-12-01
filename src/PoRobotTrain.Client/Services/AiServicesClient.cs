using System.Net.Http.Json;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>
/// Trim-safe typed Blazor WASM client for the non-blocking Part B AI enhancement endpoints (<c>/api/ai/*</c>).
/// </summary>
public sealed class AiServicesClient(HttpClient http)
{
    public async Task<BanterResponse?> RequestBanterAsync(BanterRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/banter", req, RobotJsonContext.Default.BanterRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.BanterResponse, ct);
    }

    public async Task<CurriculumGenerationResponse?> GenerateCurriculumAsync(CurriculumGenerationRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/curriculum", req, RobotJsonContext.Default.CurriculumGenerationRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.CurriculumGenerationResponse, ct);
    }

    public async Task<BcDemoUploadResponse?> UploadBcDemoAsync(BcDemoUploadRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/bc/demos", req, RobotJsonContext.Default.BcDemoUploadRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.BcDemoUploadResponse, ct);
    }

    public async Task<SceneCriticResponse?> EvaluateSceneAsync(SceneCriticRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/scene-critic", req, RobotJsonContext.Default.SceneCriticRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.SceneCriticResponse, ct);
    }

    public async Task<DiagnosticsCopilotResponse?> QueryCopilotAsync(DiagnosticsCopilotRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/copilot", req, RobotJsonContext.Default.DiagnosticsCopilotRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.DiagnosticsCopilotResponse, ct);
    }

    public async Task<RewardAdvisorResponse?> AdviseRewardsAsync(RewardAdvisorRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/reward-advisor", req, RobotJsonContext.Default.RewardAdvisorRequest, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync(RobotJsonContext.Default.RewardAdvisorResponse, ct);
    }
}

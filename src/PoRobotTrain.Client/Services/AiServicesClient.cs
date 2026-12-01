using System.Net.Http.Json;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>
/// Typed Blazor WASM client for the non-blocking Part B AI enhancement endpoints (<c>/api/ai/*</c>).
/// </summary>
public sealed class AiServicesClient(HttpClient http)
{
    public async Task<BanterResponse?> RequestBanterAsync(BanterRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/banter", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<BanterResponse>(ct);
    }

    public async Task<CurriculumGenerationResponse?> GenerateCurriculumAsync(CurriculumGenerationRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/curriculum", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<CurriculumGenerationResponse>(ct);
    }

    public async Task<BcDemoUploadResponse?> UploadBcDemoAsync(BcDemoUploadRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/bc/demos", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<BcDemoUploadResponse>(ct);
    }

    public async Task<SceneCriticResponse?> EvaluateSceneAsync(SceneCriticRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/scene-critic", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<SceneCriticResponse>(ct);
    }

    public async Task<DiagnosticsCopilotResponse?> QueryCopilotAsync(DiagnosticsCopilotRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/copilot", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<DiagnosticsCopilotResponse>(ct);
    }

    public async Task<RewardAdvisorResponse?> AdviseRewardsAsync(RewardAdvisorRequest req, CancellationToken ct = default)
    {
        using var resp = await http.PostAsJsonAsync("api/ai/reward-advisor", req, ct);
        resp.EnsureSuccessStatusCode();
        return await resp.Content.ReadFromJsonAsync<RewardAdvisorResponse>(ct);
    }
}

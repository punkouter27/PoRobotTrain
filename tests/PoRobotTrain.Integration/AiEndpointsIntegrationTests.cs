using System.Net;
using System.Net.Http.Json;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Mvc.Testing;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Integration;

[Collection("ApiHost")]
public sealed class AiEndpointsIntegrationTests
{
    private static WebApplicationFactory<Program> CreateFactory() =>
        new WebApplicationFactory<Program>()
            .WithWebHostBuilder(b => b.UseEnvironment("Test"));

    [Fact]
    public async Task BanterEndpointReturnsFallbackAndCachesRepeatedRequests()
    {
        await using var factory = CreateFactory();
        using var client = factory.CreateClient();

        var req = new BanterRequest("kick_execute", "focused", 42.0f, "align_kick");
        var r1 = await client.PostAsJsonAsync("/api/ai/banter", req);
        Assert.Equal(HttpStatusCode.OK, r1.StatusCode);
        var body1 = await r1.Content.ReadFromJsonAsync<BanterResponse>();
        Assert.NotNull(body1);
        Assert.False(body1.FromCache);
        Assert.Equal("phrase-bank-fallback", body1.Source);

        var r2 = await client.PostAsJsonAsync("/api/ai/banter", req);
        var body2 = await r2.Content.ReadFromJsonAsync<BanterResponse>();
        Assert.NotNull(body2);
        Assert.True(body2.FromCache);
        Assert.Equal(body1.Utterance, body2.Utterance);
    }

    [Fact]
    public async Task CurriculumBcSceneCopilotRewardEndpointsAllSucceedWithFallbacks()
    {
        await using var factory = CreateFactory();
        using var client = factory.CreateClient();

        // #14 Curriculum
        var currResp = await client.PostAsJsonAsync("/api/ai/curriculum",
            new CurriculumGenerationRequest("sha256-abc", "lateral_slip_left", 0.01f, -0.02f, 0.8f));
        Assert.Equal(HttpStatusCode.OK, currResp.StatusCode);
        var curr = await currResp.Content.ReadFromJsonAsync<CurriculumGenerationResponse>();
        Assert.NotNull(curr);
        Assert.Equal(2, curr.Scenarios.Count);

        // #15 BC Demo
        var bcResp = await client.PostAsJsonAsync("/api/ai/bc/demos",
            new BcDemoUploadRequest("wave_right", 120, 26, 2400, "deadbeef1234"));
        Assert.Equal(HttpStatusCode.OK, bcResp.StatusCode);
        var bc = await bcResp.Content.ReadFromJsonAsync<BcDemoUploadResponse>();
        Assert.NotNull(bc);
        Assert.Contains("wave_right", bc.JobId, StringComparison.Ordinal);

        // #16 Scene Critic
        var sceneResp = await client.PostAsJsonAsync("/api/ai/scene-critic",
            new SceneCriticRequest("phash-001", "R1_Stand", 0.08f, FootContactOk: true));
        Assert.Equal(HttpStatusCode.OK, sceneResp.StatusCode);
        var scene = await sceneResp.Content.ReadFromJsonAsync<SceneCriticResponse>();
        Assert.NotNull(scene);
        Assert.True(scene.Passed);

        // #19 Copilot
        var copilotResp = await client.PostAsJsonAsync("/api/ai/copilot",
            new DiagnosticsCopilotRequest("Why is knee warm?", "hold_centre", 68.5f, 0.12f));
        Assert.Equal(HttpStatusCode.OK, copilotResp.StatusCode);
        var copilot = await copilotResp.Content.ReadFromJsonAsync<DiagnosticsCopilotResponse>();
        Assert.NotNull(copilot);
        Assert.Contains("Thermal", copilot.Summary, StringComparison.OrdinalIgnoreCase);

        // #20 Reward Advisor
        var rewardResp = await client.PostAsJsonAsync("/api/ai/reward-advisor",
            new RewardAdvisorRequest("hold_centre", ["ACTION_JITTER", "ANKLE_TORQUE_LIMIT"], 14.2f, 0.02f));
        Assert.Equal(HttpStatusCode.OK, rewardResp.StatusCode);
        var reward = await rewardResp.Content.ReadFromJsonAsync<RewardAdvisorResponse>();
        Assert.NotNull(reward);
        Assert.Equal(2, reward.Suggestions.Count);
    }

    [Fact]
    public async Task BanterEndpointReturnsBadRequestOnValidationFailure()
    {
        await using var factory = CreateFactory();
        using var client = factory.CreateClient();

        var resp = await client.PostAsJsonAsync("/api/ai/banter", new BanterRequest("", "calm", 40f));
        Assert.Equal(HttpStatusCode.BadRequest, resp.StatusCode);
    }
}

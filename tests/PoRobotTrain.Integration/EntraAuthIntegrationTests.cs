using System.Net;
using System.Net.Http.Json;
using Microsoft.AspNetCore.Authentication;
using Microsoft.AspNetCore.Authentication.OpenIdConnect;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Mvc.Testing;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.DependencyInjection.Extensions;
using Microsoft.Extensions.Options;
using Microsoft.IdentityModel.Protocols.OpenIdConnect;
using PoRobotTrain.Api.Features.Auth;
using PoRobotTrain.Api.Features.RobotControl;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Integration;

[Collection("ApiHost")]
public sealed class EntraAuthIntegrationTests
{
    private const string TestTenantId = "11111111-2222-3333-4444-555555555555";
    private const string TestClientId = "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee";

    private sealed class StubRobotControlClient : IRobotControlClient
    {
        public Task<RobotStatusDto> GetStatusAsync(string? skillsSince = null, CancellationToken ct = default) =>
            Task.FromResult(new RobotStatusDto(
                Job: null, LastResult: "idle", Previewed: null, Checked: null, CheckAgeS: null,
                CanRunRobot: false, WhyNotRun: "preview first", MirrorSamples: 0,
                Results: new(), Head: new(), Telemetry: new(), Behaviours: [],
                JointNames: [.. RobotJointCatalog.All.Select(j => j.Name)],
                JointLimitsDeg: [.. RobotJointCatalog.All.Select(j => new[] { j.MinDeg, j.MaxDeg })],
                JointDefaultsDeg: [.. RobotJointCatalog.All.Select(j => j.DefaultDeg)],
                Lines: ["service ready"]));

        public Task<CommandResultDto> PreviewAsync(PreviewRequest request, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> CheckAsync(BehaviourParamsDto request, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> MonitorAsync(ActionModeRequest? request = null, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> SnapshotAsync(ActionModeRequest? request = null, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> MoveJointAsync(MoveJointRequest request, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> RunAsync(RunRequest request, CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<CommandResultDto> StopAsync(CancellationToken ct = default) => Task.FromResult(new CommandResultDto(true));
        public Task<byte[]> GetViewPngAsync(string? mode = null, string? cam = null, int? j = null, double? deg = null, CancellationToken ct = default) =>
            Task.FromResult(Array.Empty<byte>());
        public Task<AssistantInterpretResponse> InterpretAsync(AssistantInterpretRequest request, CancellationToken ct = default) =>
            Task.FromResult(new AssistantInterpretResponse(true, "behaviour", "neck_nod", "Neck Nod", 10.0));
        public Task<ForwardResult> ForwardAsync(HttpMethod method, string pathAndQuery, byte[]? body, CancellationToken ct = default) =>
            Task.FromResult(new ForwardResult(200, "application/json", """{"ok": true}"""u8.ToArray()));
    }

    private static WebApplicationFactory<Program> CreateFactory(bool withEntra) =>
        new WebApplicationFactory<Program>().WithWebHostBuilder(b =>
        {
            b.UseEnvironment("Test");
            if (withEntra)
            {
                b.UseSetting("Entra:TenantId", TestTenantId);
                b.UseSetting("Entra:ClientId", TestClientId);
                b.UseSetting("Entra:ClientSecret", "test-only-placeholder-secret");
                b.UseSetting("Entra:OwnerEmail", "owner@example.com");
            }
            b.ConfigureServices(services =>
            {
                services.RemoveAll<IRobotControlClient>();
                services.AddSingleton<IRobotControlClient>(new StubRobotControlClient());
            });
        });

    [Fact]
    public async Task HealthLiveDiagLoginAndAuthEndpointsRemainAnonymousWhenEntraConfigured()
    {
        using var factory = CreateFactory(withEntra: true);
        using var client = factory.CreateClient(new WebApplicationFactoryClientOptions { AllowAutoRedirect = false });

        var health = await client.GetAsync("/health");
        Assert.Equal(HttpStatusCode.OK, health.StatusCode);
        var healthJson = await health.Content.ReadAsStringAsync();
        Assert.Contains("\"entra-auth\"", healthJson, StringComparison.Ordinal);

        Assert.Equal(HttpStatusCode.OK, (await client.GetAsync("/health/live")).StatusCode);
        Assert.Equal(HttpStatusCode.OK, (await client.GetAsync("/login")).StatusCode);
        Assert.Equal(HttpStatusCode.OK, (await client.GetAsync("/signin")).StatusCode);

        var diag = await client.GetFromJsonAsync<DiagSnapshotDto>("/api/diag");
        Assert.NotNull(diag);
        Assert.True(diag.EntraConfigured);
        Assert.Equal($"https://login.microsoftonline.com/{TestTenantId}/v2.0", diag.EntraAuthority);
        Assert.Contains("Configured", diag.EntraStatus, StringComparison.Ordinal);

        var config = await client.GetFromJsonAsync("/auth/config", RobotJsonContext.Default.AuthConfigDto);
        Assert.NotNull(config);
        Assert.True(config.MicrosoftEnabled);
        Assert.True(config.OwnerRestricted);
        Assert.False(config.LocalLoopbackFallback);

        var me = await client.GetFromJsonAsync("/auth/me", RobotJsonContext.Default.AuthStateDto);
        Assert.NotNull(me);
        Assert.False(me.IsAuthenticated);
        Assert.True(me.MicrosoftEnabled);
    }

    [Fact]
    public async Task EntraConfiguredProtectsRobotApiWhilePreservingLoopbackEstop()
    {
        using var factory = CreateFactory(withEntra: true);
        using var client = factory.CreateClient(new WebApplicationFactoryClientOptions { AllowAutoRedirect = false });

        var unauthStatus = await client.GetAsync("/api/robot/status");
        Assert.Equal(HttpStatusCode.Unauthorized, unauthStatus.StatusCode);

        // Software E-STOP on loopback remains immediately reachable for physical safety.
        var estop = await client.PostAsync("/api/robot/estop", new StringContent("{}"));
        Assert.Equal(HttpStatusCode.OK, estop.StatusCode);

        using var authedReq = new HttpRequestMessage(HttpMethod.Get, "/api/robot/status");
        authedReq.Headers.Add(LocalOperatorAuthHandler.UserHeader, "owner@example.com");
        var authedStatus = await client.SendAsync(authedReq);
        Assert.Equal(HttpStatusCode.OK, authedStatus.StatusCode);

        using var meReq = new HttpRequestMessage(HttpMethod.Get, "/auth/me");
        meReq.Headers.Add(LocalOperatorAuthHandler.UserHeader, "owner@example.com");
        var meResp = await client.SendAsync(meReq);
        var me = await meResp.Content.ReadFromJsonAsync(RobotJsonContext.Default.AuthStateDto);
        Assert.NotNull(me);
        Assert.True(me.IsAuthenticated);
        Assert.Equal("owner@example.com", me.Email);
    }

    [Fact]
    public async Task EntraOidcSchemeUsesPkceFormPostAndMicrosoftV2Authority()
    {
        using var factory = CreateFactory(withEntra: true);
        using var _ = factory.CreateClient();

        var schemes = factory.Services.GetRequiredService<IAuthenticationSchemeProvider>();
        var oidcScheme = await schemes.GetSchemeAsync(OpenIdConnectDefaults.AuthenticationScheme);
        Assert.NotNull(oidcScheme);

        var oidcOptions = factory.Services.GetRequiredService<IOptionsMonitor<OpenIdConnectOptions>>()
            .Get(OpenIdConnectDefaults.AuthenticationScheme);
        Assert.Equal($"https://login.microsoftonline.com/{TestTenantId}/v2.0", oidcOptions.Authority);
        Assert.Equal(TestClientId, oidcOptions.ClientId);
        Assert.Equal(OpenIdConnectResponseType.Code, oidcOptions.ResponseType);
        Assert.Equal(OpenIdConnectResponseMode.FormPost, oidcOptions.ResponseMode);
        Assert.True(oidcOptions.UsePkce);
        Assert.False(oidcOptions.SaveTokens);
        Assert.Equal(EntraAuthenticationSetup.SessionScheme, oidcOptions.SignInScheme);
        Assert.Contains("openid", oidcOptions.Scope);
        Assert.Contains("profile", oidcOptions.Scope);
        Assert.Contains("email", oidcOptions.Scope);
    }

    [Fact]
    public async Task LocalLoopbackModeAuthenticatesOperatorAndSanitisesLoginRedirect()
    {
        using var factory = CreateFactory(withEntra: false);
        using var client = factory.CreateClient(new WebApplicationFactoryClientOptions { AllowAutoRedirect = false });

        var me = await client.GetFromJsonAsync("/auth/me", RobotJsonContext.Default.AuthStateDto);
        Assert.NotNull(me);
        Assert.True(me.IsAuthenticated);
        Assert.Equal(LocalOperatorAuthHandler.LocalOperatorEmail, me.Email);
        Assert.Equal("local-loopback", me.AuthMode);
        Assert.False(me.MicrosoftEnabled);

        var diag = await client.GetFromJsonAsync<DiagSnapshotDto>("/api/diag");
        Assert.NotNull(diag);
        Assert.False(diag.EntraConfigured);

        var localLogin = await client.GetAsync("/auth/login/microsoft?returnUrl=%2Fskills");
        Assert.Equal(HttpStatusCode.Redirect, localLogin.StatusCode);
        Assert.Equal("/skills", localLogin.Headers.Location?.ToString());

        var openRedirect = await client.GetAsync("/auth/login/microsoft?returnUrl=%2F%2Fevil.example");
        Assert.Equal(HttpStatusCode.Redirect, openRedirect.StatusCode);
        Assert.Equal("/", openRedirect.Headers.Location?.ToString());
    }

    [Fact]
    public async Task LogoutEndpointClearsSessionCookie()
    {
        using var factory = CreateFactory(withEntra: false);
        using var client = factory.CreateClient();

        var resp = await client.PostAsync("/auth/logout", content: null);
        Assert.Equal(HttpStatusCode.OK, resp.StatusCode);
        var body = await resp.Content.ReadAsStringAsync();
        Assert.Contains("\"signedOut\":true", body, StringComparison.Ordinal);
    }
}

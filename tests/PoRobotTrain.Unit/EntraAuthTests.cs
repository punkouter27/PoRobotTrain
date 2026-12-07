using System.Net;
using System.Security.Claims;
using System.Text;
using System.Text.Json;
using Microsoft.Extensions.Configuration;
using Microsoft.IdentityModel.Tokens;
using PoRobotTrain.Api.Features.Auth;
using PoRobotTrain.Client.Services;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

public sealed class EntraAuthTests
{
    [Fact]
    public void OptionsBindFromEntraOrAzureAdFallback()
    {
        var cfg = new ConfigurationBuilder()
            .AddInMemoryCollection(new Dictionary<string, string?>
            {
                ["AzureAd:TenantId"] = "11111111-1111-1111-1111-111111111111",
                ["AzureAd:ClientId"] = "client-123",
                ["AzureAd:ClientSecret"] = "secret-xyz",
                ["AzureAd:OwnerEmail"] = "owner@example.com",
            })
            .Build();

        var opts = EntraAuthOptions.BindFrom(cfg);
        Assert.True(opts.IsConfigured);
        Assert.Equal("https://login.microsoftonline.com/11111111-1111-1111-1111-111111111111/v2.0", opts.Authority);
        Assert.Equal("owner@example.com", opts.OwnerEmail);

        var incomplete = EntraAuthOptions.BindFrom(new ConfigurationBuilder()
            .AddInMemoryCollection(new Dictionary<string, string?> { ["Entra:ClientId"] = "only-id" })
            .Build());
        Assert.False(incomplete.IsConfigured);
        Assert.Equal("https://login.microsoftonline.com/common/v2.0", incomplete.Authority);
    }

    [Fact]
    public void MicrosoftIssuerValidatorEnforcesHttpsHostPathAndTenant()
    {
        const string tenant = "11111111-1111-1111-1111-111111111111";
        const string valid = $"https://login.microsoftonline.com/{tenant}/v2.0";

        Assert.Equal(valid, EntraAuthenticationSetup.ValidateMicrosoftIssuer(valid, tenant));
        Assert.Equal(valid, EntraAuthenticationSetup.ValidateMicrosoftIssuer(valid, "common"));

        Assert.Throws<SecurityTokenInvalidIssuerException>(() =>
            EntraAuthenticationSetup.ValidateMicrosoftIssuer($"https://login.microsoftonline.com/22222222-2222-2222-2222-222222222222/v2.0", tenant));
        Assert.Throws<SecurityTokenInvalidIssuerException>(() =>
            EntraAuthenticationSetup.ValidateMicrosoftIssuer($"http://login.microsoftonline.com/{tenant}/v2.0", tenant));
        Assert.Throws<SecurityTokenInvalidIssuerException>(() =>
            EntraAuthenticationSetup.ValidateMicrosoftIssuer($"https://evil.example.com/{tenant}/v2.0", "common"));
        Assert.Throws<SecurityTokenInvalidIssuerException>(() =>
            EntraAuthenticationSetup.ValidateMicrosoftIssuer($"https://login.microsoftonline.com/{tenant}/v2.0?foo=bar", tenant));
    }

    [Fact]
    public void OwnerAccessChecksAllowListAndExtractsPreferredEmail()
    {
        var restricted = new OwnerAccess(new EntraAuthOptions { OwnerEmail = "owner@example.com; backup@example.com" });

        var owner = new ClaimsPrincipal(new ClaimsIdentity(
            [new Claim("preferred_username", "OWNER@example.com")], "oidc"));
        var stranger = new ClaimsPrincipal(new ClaimsIdentity(
            [new Claim("preferred_username", "other@example.com")], "oidc"));
        var anonymous = new ClaimsPrincipal(new ClaimsIdentity());

        Assert.True(restricted.IsOwner(owner));
        Assert.False(restricted.IsOwner(stranger));
        Assert.False(restricted.IsOwner(anonymous));
        Assert.Equal("OWNER@example.com", OwnerAccess.GetEmail(owner));

        var open = new OwnerAccess(new EntraAuthOptions());
        Assert.True(open.IsOwner(stranger));
        Assert.False(open.IsOwner(anonymous));
    }

    [Fact]
    public void SafeLocalUrlBlocksOpenRedirects()
    {
        Assert.Equal("/skills?tab=brains", AuthEndpoints.SafeLocalUrl("/skills?tab=brains"));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl(null));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl(""));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl("//evil.example"));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl("/\\evil.example"));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl("https://evil.example/login"));
        Assert.Equal("/", AuthEndpoints.SafeLocalUrl("/ok\r\nLocation: https://evil.example"));
    }

    [Fact]
    public async Task BffAuthenticationStateProviderReadsAuthMePayload()
    {
        var payload = JsonSerializer.Serialize(
            new AuthStateDto(true, "Matt", "matt@example.com", ["Operator"], "entra", true, "/"),
            RobotJsonContext.Default.AuthStateDto);

        using var http = new HttpClient(new StubHandler(HttpStatusCode.OK, payload))
        {
            BaseAddress = new Uri("http://localhost"),
        };
        var provider = new BffAuthenticationStateProvider(http);
        var state = await provider.GetAuthenticationStateAsync();

        Assert.True(state.User.Identity?.IsAuthenticated);
        Assert.Equal("matt@example.com", state.User.FindFirst("preferred_username")?.Value);
        Assert.Equal("entra", state.User.FindFirst("auth_mode")?.Value);
        Assert.True(state.User.IsInRole("Operator"));
    }

    [Fact]
    public void AuthAndDiagContractsRoundTripThroughSourceGeneratedJson()
    {
        var diag = new DiagSnapshotDto(
            "PoRobotTrain", "261207", "Production", "http://127.0.0.1:8765", true, null, 26,
            EntraConfigured: true,
            EntraAuthority: "https://login.microsoftonline.com/common/v2.0",
            EntraStatus: "Configured (common)");

        var json = JsonSerializer.Serialize(diag, RobotJsonContext.Default.DiagSnapshotDto);
        var roundTrip = JsonSerializer.Deserialize(json, RobotJsonContext.Default.DiagSnapshotDto)!;

        Assert.True(roundTrip.EntraConfigured);
        Assert.Equal("https://login.microsoftonline.com/common/v2.0", roundTrip.EntraAuthority);
        Assert.Equal("Configured (common)", roundTrip.EntraStatus);
    }

    private sealed class StubHandler(HttpStatusCode status, string body) : HttpMessageHandler
    {
        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken) =>
            Task.FromResult(new HttpResponseMessage(status)
            {
                Content = new StringContent(body, Encoding.UTF8, "application/json"),
            });
    }
}

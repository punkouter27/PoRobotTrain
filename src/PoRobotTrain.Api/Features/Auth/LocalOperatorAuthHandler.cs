using System.Net;
using System.Security.Claims;
using System.Text.Encodings.Web;
using Microsoft.AspNetCore.Authentication;
using Microsoft.Extensions.Options;

namespace PoRobotTrain.Api.Features.Auth;

/// <summary>
/// Supports two safe local-only identities without weakening Microsoft Entra sign-in:
/// 1. Explicit <c>X-Fake-User</c> / <c>X-Fake-Roles</c> headers in Development or Test environments only.
/// 2. Direct loopback local-console fallback (<c>operator@localhost</c>) ONLY when Entra OIDC is not configured
///    (offline robot laptop / local verification), with no reverse-proxy headers present.
/// When Entra OIDC IS configured, loopback fallback is disabled and real Microsoft sign-in is required.
/// </summary>
public sealed class LocalOperatorAuthHandler(
    IOptionsMonitor<AuthenticationSchemeOptions> options,
    ILoggerFactory logger,
    UrlEncoder encoder,
    IHostEnvironment environment,
    EntraAuthOptions entra)
    : AuthenticationHandler<AuthenticationSchemeOptions>(options, logger, encoder)
{
    public const string SchemeName = "PoRobotTrain.LocalOperator";
    public const string UserHeader = "X-Fake-User";
    public const string RolesHeader = "X-Fake-Roles";
    public const string LocalOperatorRole = "LocalOperator";
    public const string LocalOperatorEmail = "operator@localhost";

    internal static bool AllowTestHeaders(IHostEnvironment env) =>
        env.IsDevelopment() || env.IsEnvironment("Test");

    internal static bool CanUseLocalOperator(HttpContext context, EntraAuthOptions entraOptions)
    {
        if (entraOptions.IsConfigured)
        {
            return false;
        }

        var host = context.Request.Host.Host;
        var loopbackHost = string.IsNullOrEmpty(host)
            || host.Equals("localhost", StringComparison.OrdinalIgnoreCase)
            || (IPAddress.TryParse(host.Trim('[', ']'), out var hostAddress) && IPAddress.IsLoopback(hostAddress));

        var remote = context.Connection.RemoteIpAddress;
        var loopbackRemote = remote is null || IPAddress.IsLoopback(remote);

        var hasProxyHeaders = context.Request.Headers.ContainsKey("Forwarded")
            || context.Request.Headers.ContainsKey("X-Forwarded-For")
            || context.Request.Headers.ContainsKey("X-Forwarded-Host");

        return loopbackHost && loopbackRemote && !hasProxyHeaders;
    }

    protected override Task<AuthenticateResult> HandleAuthenticateAsync()
    {
        if (Request.Headers.TryGetValue(UserHeader, out var explicitUser) && !string.IsNullOrWhiteSpace(explicitUser))
        {
            if (!AllowTestHeaders(environment))
            {
                return Task.FromResult(AuthenticateResult.Fail("Test auth headers are forbidden outside Development/Test."));
            }

            var user = explicitUser.ToString().Trim();
            var email = user.Contains('@', StringComparison.Ordinal) ? user : $"{user}@test.localhost";
            var claims = new List<Claim>
            {
                new(ClaimTypes.NameIdentifier, user),
                new(ClaimTypes.Name, user),
                new(ClaimTypes.Email, email),
                new("preferred_username", email),
                new("auth_mode", "test-header"),
            };

            if (Request.Headers.TryGetValue(RolesHeader, out var rolesHeader) && !string.IsNullOrWhiteSpace(rolesHeader))
            {
                foreach (var role in rolesHeader.ToString().Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
                {
                    claims.Add(new Claim(ClaimTypes.Role, role));
                }
            }

            var identity = new ClaimsIdentity(claims, SchemeName);
            return Task.FromResult(AuthenticateResult.Success(
                new AuthenticationTicket(new ClaimsPrincipal(identity), SchemeName)));
        }

        if (!CanUseLocalOperator(Context, entra))
        {
            return Task.FromResult(AuthenticateResult.NoResult());
        }

        var localIdentity = new ClaimsIdentity(
        [
            new Claim(ClaimTypes.NameIdentifier, LocalOperatorEmail),
            new Claim(ClaimTypes.Name, LocalOperatorEmail),
            new Claim(ClaimTypes.Email, LocalOperatorEmail),
            new Claim("preferred_username", LocalOperatorEmail),
            new Claim(ClaimTypes.Role, LocalOperatorRole),
            new Claim("auth_mode", "local-loopback"),
        ], SchemeName);

        return Task.FromResult(AuthenticateResult.Success(
            new AuthenticationTicket(new ClaimsPrincipal(localIdentity), SchemeName)));
    }
}

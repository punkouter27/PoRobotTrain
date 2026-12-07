using System.Security.Claims;
using Microsoft.AspNetCore.Authentication;
using Microsoft.AspNetCore.Authentication.OpenIdConnect;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Api.Features.Auth;

/// <summary>
/// Anonymous BFF auth surface (<c>/auth/me</c>, <c>/auth/config</c>, <c>/auth/login/microsoft</c>, <c>/auth/logout</c>).
/// </summary>
public static class AuthEndpoints
{
    public static IEndpointRouteBuilder MapAuthEndpoints(this IEndpointRouteBuilder app)
    {
        ArgumentNullException.ThrowIfNull(app);

        var group = app.MapGroup("/auth").WithTags("Auth").AllowAnonymous();

        group.MapGet("/me", (ClaimsPrincipal user, EntraAuthOptions entra, string? returnUrl) =>
        {
            var isAuthenticated = user.Identity?.IsAuthenticated ?? false;
            var email = isAuthenticated ? OwnerAccess.GetEmail(user) : null;
            var name = isAuthenticated ? (user.Identity?.Name ?? email) : null;
            var authMode = !isAuthenticated
                ? "anonymous"
                : user.FindFirstValue("auth_mode") ?? "entra";

            return TypedResults.Ok(new AuthStateDto(
                IsAuthenticated: isAuthenticated,
                Name: name,
                Email: email,
                Roles: [.. user.FindAll(ClaimTypes.Role).Select(c => c.Value)],
                AuthMode: authMode,
                MicrosoftEnabled: entra.IsConfigured,
                ReturnUrl: SafeLocalUrl(returnUrl)));
        })
        .WithName("AuthMe")
        .WithSummary("Current server-side authentication state for the Blazor client.");

        group.MapGet("/config", (EntraAuthOptions entra, OwnerAccess owners, IWebHostEnvironment env) =>
            TypedResults.Ok(new AuthConfigDto(
                MicrosoftEnabled: entra.IsConfigured,
                TenantId: entra.EffectiveTenant,
                Authority: entra.Authority,
                OwnerRestricted: owners.Owners.Count > 0,
                LocalLoopbackFallback: !entra.IsConfigured,
                Environment: env.EnvironmentName)))
        .WithName("AuthConfig")
        .WithSummary("Public Microsoft Entra sign-in configuration (no secrets).");

        group.MapGet("/login/microsoft", async (string? returnUrl, HttpContext http, EntraAuthOptions entra) =>
        {
            var safeReturn = SafeLocalUrl(returnUrl);
            if (entra.IsConfigured)
            {
                var props = new AuthenticationProperties { RedirectUri = safeReturn };
                return Results.Challenge(props, [OpenIdConnectDefaults.AuthenticationScheme]);
            }

            if (LocalOperatorAuthHandler.CanUseLocalOperator(http, entra))
            {
                var identity = new ClaimsIdentity(
                [
                    new Claim(ClaimTypes.NameIdentifier, LocalOperatorAuthHandler.LocalOperatorEmail),
                    new Claim(ClaimTypes.Name, LocalOperatorAuthHandler.LocalOperatorEmail),
                    new Claim(ClaimTypes.Email, LocalOperatorAuthHandler.LocalOperatorEmail),
                    new Claim("preferred_username", LocalOperatorAuthHandler.LocalOperatorEmail),
                    new Claim(ClaimTypes.Role, LocalOperatorAuthHandler.LocalOperatorRole),
                    new Claim("auth_mode", "local-loopback"),
                ], EntraAuthenticationSetup.SessionScheme);
                await http.SignInAsync(EntraAuthenticationSetup.SessionScheme, new ClaimsPrincipal(identity));
                return Results.Redirect(safeReturn);
            }

            return Results.Problem(
                title: "Microsoft Entra sign-in is not configured",
                detail: "Configure Entra:ClientId and Entra:ClientSecret via environment variables or Key Vault.",
                statusCode: StatusCodes.Status503ServiceUnavailable);
        })
        .WithName("AuthLoginMicrosoft")
        .WithSummary("Start the Microsoft Entra OIDC sign-in challenge.");

        group.MapPost("/logout", async (HttpContext http, EntraAuthOptions entra) =>
        {
            await http.SignOutAsync(EntraAuthenticationSetup.SessionScheme);
            return Results.Ok(new { signedOut = true, microsoftEnabled = entra.IsConfigured });
        })
        .WithName("AuthLogout")
        .WithSummary("Clear the server-side session cookie.");

        return app;
    }

    /// <summary>Allow only relative paths on this host to prevent open redirects.</summary>
    public static string SafeLocalUrl(string? returnUrl) =>
        !string.IsNullOrWhiteSpace(returnUrl)
        && returnUrl.StartsWith('/')
        && !returnUrl.StartsWith("//", StringComparison.Ordinal)
        && !returnUrl.Contains('\\', StringComparison.Ordinal)
        && !returnUrl.Any(char.IsControl)
            ? returnUrl
            : "/";
}

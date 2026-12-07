using Microsoft.AspNetCore.Authentication;
using Microsoft.AspNetCore.Authentication.OpenIdConnect;
using Microsoft.IdentityModel.Protocols.OpenIdConnect;
using Microsoft.IdentityModel.Tokens;
using Serilog;

namespace PoRobotTrain.Api.Features.Auth;

/// <summary>
/// Wires Microsoft Entra ID OpenID Connect (<c>login.microsoftonline.com/{tenant}/v2.0</c>, PKCE, <c>form_post</c>)
/// with server-managed HttpOnly session cookies and owner allow-list validation.
/// </summary>
public static class EntraAuthenticationSetup
{
    public const string SessionScheme = "PoRobotTrain.Session";
    public const string SelectorScheme = "PoRobotTrain.Auth";
    public const string SessionCookieName = "PoRobotTrain.Session";

    public static WebApplicationBuilder AddEntraAuthentication(this WebApplicationBuilder builder)
    {
        ArgumentNullException.ThrowIfNull(builder);

        var entra = EntraAuthOptions.BindFrom(builder.Configuration);
        var owners = new OwnerAccess(entra);
        var env = builder.Environment;

        builder.Services.AddSingleton(entra);
        builder.Services.AddSingleton(owners);

        var auth = builder.Services.AddAuthentication(options =>
        {
            options.DefaultScheme = SelectorScheme;
            options.DefaultChallengeScheme = SessionScheme;
        });

        auth.AddPolicyScheme(SelectorScheme, "Session cookie or local console operator", options =>
        {
            options.ForwardDefaultSelector = ctx =>
            {
                if (LocalOperatorAuthHandler.AllowTestHeaders(env)
                    && ctx.Request.Headers.ContainsKey(LocalOperatorAuthHandler.UserHeader))
                {
                    return LocalOperatorAuthHandler.SchemeName;
                }

                if (!entra.IsConfigured
                    && !ctx.Request.Cookies.ContainsKey(SessionCookieName)
                    && LocalOperatorAuthHandler.CanUseLocalOperator(ctx, entra))
                {
                    return LocalOperatorAuthHandler.SchemeName;
                }

                return SessionScheme;
            };
        });

        auth.AddScheme<AuthenticationSchemeOptions, LocalOperatorAuthHandler>(LocalOperatorAuthHandler.SchemeName, _ => { });

        auth.AddCookie(SessionScheme, options =>
        {
            options.Cookie.Name = SessionCookieName;
            options.Cookie.HttpOnly = true;
            options.Cookie.SameSite = SameSiteMode.Lax;
            options.Cookie.SecurePolicy = CookieSecurePolicy.SameAsRequest;
            options.ExpireTimeSpan = TimeSpan.FromHours(8);
            options.SlidingExpiration = true;
            options.LoginPath = "/login";
            options.Events.OnValidatePrincipal = async context =>
            {
                var ownerAccess = context.HttpContext.RequestServices.GetRequiredService<OwnerAccess>();
                if (!ownerAccess.IsOwner(context.Principal))
                {
                    context.RejectPrincipal();
                    await context.HttpContext.SignOutAsync(SessionScheme);
                }
            };
            options.Events.OnRedirectToLogin = context =>
            {
                if (context.Request.Path.StartsWithSegments("/api", StringComparison.OrdinalIgnoreCase))
                {
                    context.Response.StatusCode = StatusCodes.Status401Unauthorized;
                    return context.Response.WriteAsJsonAsync(new { status = 401, detail = "Microsoft sign-in is required." });
                }

                context.Response.Redirect(context.RedirectUri);
                return Task.CompletedTask;
            };
            options.Events.OnRedirectToAccessDenied = context =>
            {
                context.Response.StatusCode = StatusCodes.Status403Forbidden;
                return context.Response.WriteAsJsonAsync(new { status = 403, detail = "Access is denied." });
            };
        });

        if (entra.IsConfigured)
        {
            var tenant = entra.EffectiveTenant;
            auth.AddOpenIdConnect(OpenIdConnectDefaults.AuthenticationScheme, options =>
            {
                options.Authority = entra.Authority;
                options.ClientId = entra.ClientId;
                options.ClientSecret = entra.ClientSecret;
                options.SignInScheme = SessionScheme;
                options.CallbackPath = entra.CallbackPath;
                options.SignedOutCallbackPath = entra.SignedOutCallbackPath;
                options.ResponseType = OpenIdConnectResponseType.Code;
                options.ResponseMode = OpenIdConnectResponseMode.FormPost;
                options.UsePkce = true;
                options.SaveTokens = false;
                options.MapInboundClaims = false;
                options.Scope.Clear();
                options.Scope.Add("openid");
                options.Scope.Add("profile");
                options.Scope.Add("email");
                options.TokenValidationParameters.NameClaimType = "preferred_username";
                options.TokenValidationParameters.ValidateIssuer = true;
                options.TokenValidationParameters.IssuerValidator = (issuer, _, _) =>
                    ValidateMicrosoftIssuer(issuer, tenant);
                options.Events.OnTokenValidated = context =>
                {
                    var ownerAccess = context.HttpContext.RequestServices.GetRequiredService<OwnerAccess>();
                    if (ownerAccess.Owners.Count > 0 && !Guid.TryParse(tenant, out _))
                    {
                        context.Fail("Entra:TenantId must be a tenant GUID when Entra:OwnerEmail is configured.");
                    }
                    else if (!ownerAccess.IsOwner(context.Principal))
                    {
                        context.Fail("This Microsoft account is not authorized to operate PoRobotTrain.");
                    }

                    return Task.CompletedTask;
                };
                options.Events.OnRemoteFailure = context =>
                {
                    Log.Warning(context.Failure, "Microsoft Entra sign-in failed.");
                    context.HandleResponse();
                    context.Response.Redirect("/login?error=auth_failed");
                    return Task.CompletedTask;
                };
            });
        }
        else
        {
            Log.Information("Microsoft Entra OIDC not configured (Entra:ClientId/ClientSecret empty); local loopback operator fallback is active.");
        }

        builder.Services.AddAuthorizationBuilder()
            .SetDefaultPolicy(new Microsoft.AspNetCore.Authorization.AuthorizationPolicyBuilder()
                .RequireAuthenticatedUser()
                .Build());

        return builder;
    }

    public static string ValidateMicrosoftIssuer(string issuer, string configuredTenant)
    {
        if (Uri.TryCreate(issuer, UriKind.Absolute, out var uri)
            && string.Equals(uri.Scheme, Uri.UriSchemeHttps, StringComparison.OrdinalIgnoreCase)
            && string.Equals(uri.Host, "login.microsoftonline.com", StringComparison.OrdinalIgnoreCase)
            && uri.IsDefaultPort
            && string.IsNullOrEmpty(uri.Query)
            && string.IsNullOrEmpty(uri.Fragment)
            && uri.Segments.Length == 3
            && string.Equals(uri.Segments[2], "v2.0", StringComparison.OrdinalIgnoreCase)
            && Guid.TryParse(uri.Segments[1].Trim('/'), out var issuerTenant)
            && (!Guid.TryParse(configuredTenant, out var expectedTenant) || issuerTenant == expectedTenant))
        {
            return issuer;
        }

        throw new SecurityTokenInvalidIssuerException("The Microsoft Entra token issuer is not valid for this application.");
    }
}

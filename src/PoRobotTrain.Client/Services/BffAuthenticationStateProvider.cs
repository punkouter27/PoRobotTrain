using System.Net.Http.Json;
using System.Security.Claims;
using Microsoft.AspNetCore.Components;
using Microsoft.AspNetCore.Components.Authorization;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>
/// Derives Blazor WASM authentication state from the API's <c>GET /auth/me</c> BFF endpoint.
/// Tokens remain server-side in the HttpOnly session cookie; the browser client never sees secrets.
/// </summary>
public sealed class BffAuthenticationStateProvider(HttpClient http) : AuthenticationStateProvider
{
    private static readonly AuthenticationState Anonymous =
        new(new ClaimsPrincipal(new ClaimsIdentity()));

    public override async Task<AuthenticationState> GetAuthenticationStateAsync()
    {
        try
        {
            var me = await http.GetFromJsonAsync("/auth/me", RobotJsonContext.Default.AuthStateDto);
            if (me is null || !me.IsAuthenticated)
            {
                return Anonymous;
            }

            var claims = new List<Claim>();
            if (!string.IsNullOrWhiteSpace(me.Name))
            {
                claims.Add(new Claim(ClaimTypes.Name, me.Name));
            }
            if (!string.IsNullOrWhiteSpace(me.Email))
            {
                claims.Add(new Claim(ClaimTypes.Email, me.Email));
                claims.Add(new Claim("preferred_username", me.Email));
            }
            claims.Add(new Claim("auth_mode", string.IsNullOrWhiteSpace(me.AuthMode) ? "entra" : me.AuthMode));
            foreach (var role in me.Roles)
            {
                claims.Add(new Claim(ClaimTypes.Role, role));
            }

            var identity = new ClaimsIdentity(claims, authenticationType: "bff");
            return new AuthenticationState(new ClaimsPrincipal(identity));
        }
        catch (HttpRequestException)
        {
            return Anonymous;
        }
        catch (System.Text.Json.JsonException)
        {
            return Anonymous;
        }
    }

    public async Task SignOutAsync(NavigationManager nav)
    {
        ArgumentNullException.ThrowIfNull(nav);
        try
        {
            using var _ = await http.PostAsync("/auth/logout", content: null);
        }
        catch (HttpRequestException)
        {
            // Session cookie may already be cleared; reload to /login either way.
        }
        NotifyAuthenticationStateChanged(Task.FromResult(Anonymous));
        nav.NavigateTo("/login", forceLoad: true);
    }
}

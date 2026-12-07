using System.Text.Json.Serialization;

namespace PoRobotTrain.Shared.Contracts;

/// <summary>Server-side session identity returned by GET /auth/me for the Blazor WASM client.</summary>
public sealed record AuthStateDto(
    [property: JsonPropertyName("isAuthenticated")] bool IsAuthenticated,
    [property: JsonPropertyName("name")] string? Name,
    [property: JsonPropertyName("email")] string? Email,
    [property: JsonPropertyName("roles")] string[] Roles,
    [property: JsonPropertyName("authMode")] string AuthMode,
    [property: JsonPropertyName("microsoftEnabled")] bool MicrosoftEnabled,
    [property: JsonPropertyName("returnUrl")] string ReturnUrl = "/");

/// <summary>Public sign-in configuration returned by GET /auth/config (no secrets).</summary>
public sealed record AuthConfigDto(
    [property: JsonPropertyName("microsoftEnabled")] bool MicrosoftEnabled,
    [property: JsonPropertyName("tenantId")] string TenantId,
    [property: JsonPropertyName("authority")] string Authority,
    [property: JsonPropertyName("ownerRestricted")] bool OwnerRestricted,
    [property: JsonPropertyName("localLoopbackFallback")] bool LocalLoopbackFallback,
    [property: JsonPropertyName("environment")] string Environment);

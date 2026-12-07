using System.Security.Claims;

namespace PoRobotTrain.Api.Features.Auth;

/// <summary>
/// Evaluates the configured owner allow-list (<c>Entra:OwnerEmail</c>) and extracts the operator's
/// email/UPN claim from Microsoft Entra tokens or local operator identities.
/// </summary>
public sealed class OwnerAccess
{
    private static readonly char[] Separators = [',', ';'];

    public OwnerAccess(EntraAuthOptions options)
    {
        ArgumentNullException.ThrowIfNull(options);
        Owners = options.OwnerEmail
            .Split(Separators, StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries)
            .ToHashSet(StringComparer.OrdinalIgnoreCase);
    }

    public IReadOnlySet<string> Owners { get; }

    public bool IsOwner(ClaimsPrincipal? principal)
    {
        if (principal?.Identity?.IsAuthenticated != true)
        {
            return false;
        }
        if (principal.IsInRole(LocalOperatorAuthHandler.LocalOperatorRole))
        {
            return true;
        }
        if (Owners.Count == 0)
        {
            return true;
        }
        var email = GetEmail(principal);
        return !string.IsNullOrWhiteSpace(email) && Owners.Contains(email);
    }

    public static string? GetEmail(ClaimsPrincipal? principal)
    {
        if (principal is null)
        {
            return null;
        }
        return principal.FindFirstValue("preferred_username")
            ?? principal.FindFirstValue("email")
            ?? principal.FindFirstValue(ClaimTypes.Email)
            ?? principal.FindFirstValue("upn")
            ?? principal.FindFirstValue(ClaimTypes.Upn)
            ?? principal.FindFirstValue(ClaimTypes.Name)
            ?? principal.Identity?.Name;
    }
}

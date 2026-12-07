namespace PoRobotTrain.Api.Features.Auth;

/// <summary>
/// Microsoft Entra ID OIDC configuration bound from the <c>Entra</c> (or fallback <c>AzureAd</c>) section.
/// Secrets are never stored in source control; supply <see cref="ClientId"/> and <see cref="ClientSecret"/>
/// via environment variables, user-secrets, or Azure Key Vault.
/// </summary>
public sealed class EntraAuthOptions
{
    public const string SectionName = "Entra";
    public const string FallbackSectionName = "AzureAd";

    public string Instance { get; set; } = "https://login.microsoftonline.com";
    public string TenantId { get; set; } = "common";
    public string ClientId { get; set; } = string.Empty;
    public string ClientSecret { get; set; } = string.Empty;
    public string OwnerEmail { get; set; } = string.Empty;
    public string CallbackPath { get; set; } = "/signin-oidc";
    public string SignedOutCallbackPath { get; set; } = "/signout-callback-oidc";

    public bool IsConfigured =>
        !string.IsNullOrWhiteSpace(ClientId) && !string.IsNullOrWhiteSpace(ClientSecret);

    public string EffectiveTenant =>
        string.IsNullOrWhiteSpace(TenantId) ? "common" : TenantId.Trim();

    public string Authority =>
        $"{Instance.TrimEnd('/')}/{EffectiveTenant}/v2.0";

    public static EntraAuthOptions BindFrom(IConfiguration configuration)
    {
        ArgumentNullException.ThrowIfNull(configuration);

        var options = new EntraAuthOptions();
        var primary = configuration.GetSection(SectionName);
        var fallback = configuration.GetSection(FallbackSectionName);

        options.Instance = FirstNonEmpty(primary["Instance"], fallback["Instance"]) ?? options.Instance;
        options.TenantId = FirstNonEmpty(primary["TenantId"], fallback["TenantId"]) ?? options.TenantId;
        options.ClientId = FirstNonEmpty(primary["ClientId"], fallback["ClientId"]) ?? string.Empty;
        options.ClientSecret = FirstNonEmpty(primary["ClientSecret"], fallback["ClientSecret"]) ?? string.Empty;
        options.OwnerEmail = FirstNonEmpty(primary["OwnerEmail"], fallback["OwnerEmail"]) ?? string.Empty;
        options.CallbackPath = FirstNonEmpty(primary["CallbackPath"], fallback["CallbackPath"]) ?? options.CallbackPath;
        options.SignedOutCallbackPath = FirstNonEmpty(primary["SignedOutCallbackPath"], fallback["SignedOutCallbackPath"]) ?? options.SignedOutCallbackPath;

        return options;
    }

    private static string? FirstNonEmpty(string? primary, string? fallback) =>
        !string.IsNullOrWhiteSpace(primary) ? primary.Trim()
        : !string.IsNullOrWhiteSpace(fallback) ? fallback.Trim()
        : null;
}

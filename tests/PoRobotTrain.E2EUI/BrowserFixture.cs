using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

/// <summary>One Chromium for the whole run. BASE_URL points at the published Release app (scripts/run-e2eui.ps1).</summary>
public sealed class BrowserFixture : IAsyncLifetime
{
    public static string BaseUrl => (Environment.GetEnvironmentVariable("BASE_URL") ?? "http://127.0.0.1:5080").TrimEnd('/');

    private IPlaywright? _playwright;

    public IBrowser Browser { get; private set; } = null!;

    public async Task InitializeAsync()
    {
        _playwright = await Playwright.CreateAsync();
        // Hardware-accelerated WebGPU / WebGL2 when headed (scripts/run-e2eui.ps1 -Headed). Headless keeps plain Chromium
        // (SwiftShader WebGL2, no WebGPU), which /diag must show as a neutral OFF (DiagTests).
        Browser = await _playwright.Chromium.LaunchAsync(new()
        {
            Headless = !Headed,
            Args = Headed ? ["--enable-unsafe-webgpu", "--enable-gpu", "--ignore-gpu-blocklist"] : [],
        });
    }

    public static bool Headed => Environment.GetEnvironmentVariable("HEADLESS") == "0";

    /// <summary>Where screenshots go (SHOT_DIR), or null to skip them.</summary>
    public static string? ShotDir => Environment.GetEnvironmentVariable("SHOT_DIR") is { Length: > 0 } d ? Directory.CreateDirectory(d).FullName : null;

    /// <summary>A page with the first-run tour marked done (and Advanced on when asked), so it never covers the page.
    /// Page errors, console.error lines, failed requests (network failure or HTTP 4xx/5xx) and any browser dialog
    /// (alert/confirm) are collected; tests assert there are none.</summary>
    public async Task<(IBrowserContext Context, IPage Page, List<string> Errors)> OpenAsync(int width, int height, bool advanced = false)
    {
        var ctx = await Browser.NewContextAsync(new() { ViewportSize = new() { Width = width, Height = height } });
        var adv = advanced ? "1" : "0";
        await ctx.AddInitScriptAsync("try { localStorage.setItem('po.tour', 'done'); localStorage.setItem('po.advanced', '" + adv + "'); } catch (e) {}");
        var page = await ctx.NewPageAsync();
        var errors = new List<string>();
        page.PageError += (_, e) => errors.Add(e);
        page.Console += (_, m) =>
        {
            if (m.Type == "error")
            {
                errors.Add($"console.error: {m.Text} @ {m.Location}");
            }
        };
        // net::ERR_ABORTED is the app cancelling its own poll (a newer one superseded it), not a network failure.
        ctx.RequestFailed += (_, r) =>  // context-wide: also catches Web Worker fetches
        {
            if (r.Failure != "net::ERR_ABORTED")
            {
                errors.Add($"request failed: {r.Method} {r.Url} {r.Failure}");
            }
        };
        ctx.Response += async (_, r) =>
        {
            if (r.Status >= 400)
            {
                string body;
                try
                {
                    body = await r.TextAsync();
                }
                catch (PlaywrightException ex)
                {
                    body = ex.Message;
                }
                errors.Add($"HTTP {r.Status}: {r.Url} {body[..Math.Min(300, body.Length)]}");
            }
        };
        page.Dialog += async (_, d) =>
        {
            errors.Add("dialog: " + d.Message);
            await d.DismissAsync();
        };
        return (ctx, page, errors);
    }

    public async Task DisposeAsync()
    {
        await Browser.CloseAsync();
        _playwright?.Dispose();
    }
}

[CollectionDefinition("browser")]
public sealed class BrowserTestGroup : ICollectionFixture<BrowserFixture>;

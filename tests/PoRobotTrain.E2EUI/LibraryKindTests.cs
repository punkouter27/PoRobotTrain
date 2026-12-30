using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

[Collection("browser")]
public sealed class LibraryKindTests(BrowserFixture fx)
{
    /// <summary>docs/prd.md F1/F3: the Library labels behaviours by kind and filters stand vs world.</summary>
    [Fact]
    public async Task LibraryShowsKindsAndFiltersStandFromWorld()
    {
        var (ctx, page, errors) = await fx.OpenAsync(1366, 800);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/library", new() { WaitUntil = WaitUntilState.NetworkIdle });
            var libToggle = page.Locator(".hs-col--virtual .step2-lib summary").First;
            await libToggle.WaitForAsync(new() { Timeout = 15_000 });
            await libToggle.ClickAsync();
            var filters = page.Locator(".lib-kinds .po-chip");
            await filters.First.WaitForAsync();
            Assert.Equal(4, await filters.CountAsync());
            await page.Locator(".lib-skill").First.WaitForAsync(new() { Timeout = 15_000 });
            Assert.True(await page.Locator(".lib-skill .kind-pill").CountAsync() > 0, "every trained skill shows its kind");

            await filters.Nth(1).ClickAsync(); // Stand behaviours
            foreach (var card in await page.Locator(".lib-skill").AllAsync())
            {
                Assert.True(await card.Locator(".kind-pill--stand").CountAsync() > 0, "the stand filter lists stand behaviours only");
            }

            // Consolidated Run page checks: no Advanced checkbox, 3 virtual environments, Step 3 Copy to R1 button on UNITE brains, and updated Help guide
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.Load });
            await page.Locator(".env-bar .po-chip").First.WaitForAsync(new() { Timeout = 15_000 });
            Assert.Equal(0, await page.Locator(".adv-toggle").CountAsync());
            Assert.Equal(3, await page.Locator(".env-bar .po-chip").CountAsync());

            await page.GotoAsync(BrowserFixture.BaseUrl + "/?do=brain", new() { WaitUntil = WaitUntilState.Load });
            await page.Locator(".hs-col--real [data-test='copy-to-robot']").WaitForAsync(new() { Timeout = 15_000 });
            Assert.Equal(1, await page.Locator(".hs-col--real [data-test='copy-to-robot']").CountAsync());

            await page.Locator(".help-btn").ClickAsync();
            await page.Locator("#help-drawer .help-md h2").First.WaitForAsync(new() { Timeout = 10_000 });
            var helpTitle = await page.Locator("#help-drawer .help-md h2").First.TextContentAsync();
            Assert.Contains("UI Guide", helpTitle ?? string.Empty, StringComparison.OrdinalIgnoreCase);

            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }

    /// <summary>Clicking Virtual 3D inside Step 2's embedded Behaviour Library loads the brain directly into
    /// Step 2's existing 3D viewer without spawning a separate modal canvas.</summary>
    [Fact]
    public async Task Virtual3DButtonInStep2LoadsBrainDirectlyIntoStep2Viewer()
    {
        var (ctx, page, errors) = await fx.OpenAsync(1366, 800);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.Load });
            var step2Lib = page.Locator(".hs-col--virtual .step2-lib");
            await step2Lib.WaitForAsync(new() { Timeout = 15_000 });
            await step2Lib.Locator("summary").First.ClickAsync();

            var brainsTab = step2Lib.Locator(".lib-tabs .po-chip").Nth(1);
            await brainsTab.ClickAsync();
            var virtualBtn = step2Lib.Locator(".lib-skill .po-btn--blue:not(:disabled)").First;
            await virtualBtn.WaitForAsync(new() { Timeout = 15_000 });
            await virtualBtn.ClickAsync();

            Assert.Equal(0, await page.Locator(".v3d-modal").CountAsync());
            await page.Locator(".hs-col--virtual canvas.twin-canvas").WaitForAsync(new() { Timeout = 15_000 });
            await page.Locator(".hs-col--virtual .virt-tabs .po-chip").First.WaitForAsync(new() { Timeout = 15_000 });
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }
}

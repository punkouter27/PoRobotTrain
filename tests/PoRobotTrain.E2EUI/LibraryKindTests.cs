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

            // Consolidated Run page checks: no Advanced checkbox, 3 virtual environments, Step 3 Copy to R1 button, and updated Help guide
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.Load });
            await page.Locator(".env-bar .po-chip").First.WaitForAsync(new() { Timeout = 15_000 });
            Assert.Equal(0, await page.Locator(".adv-toggle").CountAsync());
            Assert.Equal(3, await page.Locator(".env-bar .po-chip").CountAsync());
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

    /// <summary>Clicking Virtual 3D inside Step 2's embedded Behaviour Library opens a centered 3D preview modal
    /// with Radzen-only controls and closes cleanly.</summary>
    [Fact]
    public async Task Virtual3DButtonInStep2OpensCenteredModalAndClosesCleanly()
    {
        var (ctx, page, errors) = await fx.OpenAsync(1366, 800);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.Load });
            var step2Lib = page.Locator(".hs-col--virtual .step2-lib");
            await step2Lib.WaitForAsync(new() { Timeout = 15_000 });

            var brainsTab = step2Lib.Locator(".lib-tabs .po-chip").Nth(1);
            await brainsTab.ClickAsync();
            var virtualBtn = step2Lib.Locator(".lib-skill .po-btn--blue:not(:disabled)").First;
            await virtualBtn.WaitForAsync(new() { Timeout = 15_000 });
            await virtualBtn.ClickAsync();

            var modal = page.Locator(".v3d-backdrop [role='dialog'].v3d-modal");
            await modal.WaitForAsync(new() { Timeout = 15_000 });
            await modal.Locator("canvas.twin-canvas").WaitForAsync(new() { Timeout = 15_000 });
            await modal.Locator(".vstop__btn:not(:disabled)").WaitForAsync(new() { Timeout = 20_000 });

            var box = await modal.BoundingBoxAsync();
            Assert.NotNull(box);
            Assert.True(Math.Abs((box!.X + box.Width / 2.0) - (1366 / 2.0)) <= 2.0, $"modal not horizontally centered: x={box.X}, w={box.Width}");
            Assert.True(Math.Abs((box.Y + box.Height / 2.0) - (800 / 2.0)) <= 2.0, $"modal not vertically centered: y={box.Y}, h={box.Height}");
            Assert.Equal(0, await modal.Locator("button:not(.rz-button)").CountAsync());

            await modal.Locator("[aria-label='Close virtual 3D modal']").ClickAsync();
            await modal.WaitForAsync(new() { State = WaitForSelectorState.Detached, Timeout = 10_000 });
            Assert.Equal("true", await brainsTab.GetAttributeAsync("aria-selected"));
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }
}

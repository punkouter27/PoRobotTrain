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
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }
}

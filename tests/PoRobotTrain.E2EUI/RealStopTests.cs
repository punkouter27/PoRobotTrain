using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

/// <summary>
/// docs/prd.md B1 (owner decision 2026-11-30): the red STOP belongs to the real robot. It sits at the top of the
/// real-robot column on the Robots page, is always enabled, answers Esc, and is not in the page header or on pages
/// that cannot move the robot.
/// </summary>
[Collection("browser")]
public sealed class RealStopTests(BrowserFixture fx)
{
    [Theory]
    [InlineData(1366, 800)]
    [InlineData(390, 844)]
    public async Task StopSitsInTheRealColumnOnlyAndAnswersEsc(int width, int height)
    {
        var (ctx, page, errors) = await fx.OpenAsync(width, height);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.NetworkIdle });
            var stop = page.Locator(".rc-col--real .estop__btn");
            await stop.WaitForAsync();
            Assert.True(await stop.IsVisibleAsync());
            Assert.True(await stop.IsEnabledAsync(), "the real STOP is never disabled");
            Assert.Equal(1, await page.Locator(".estop__btn").CountAsync());
            Assert.Equal(0, await page.Locator(".po-header .estop").CountAsync());
            Assert.Equal(0, await page.Locator(".rc-col--virtual .estop").CountAsync());

            await page.Keyboard.PressAsync("Escape");
            await page.Locator(".rc-col--real .estop__toast").WaitForAsync(new() { Timeout = 10_000 });

            await page.GotoAsync(BrowserFixture.BaseUrl + "/library", new() { WaitUntil = WaitUntilState.NetworkIdle });
            await page.Locator(".po-main").WaitForAsync();
            Assert.Equal(0, await page.Locator(".estop__btn").CountAsync());
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }
}

using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

/// <summary>
/// docs/prd.md B1 (owner decision 2026-11-30): the red STOP belongs to the real robot. It sits in the Ready panel
/// (step 1) of the Run page whatever is chosen to run, exactly once, is always enabled, answers Esc, and is not in the
/// page header, in the virtual robot's step or on pages that cannot move the robot.
/// </summary>
[Collection("browser")]
public sealed class RealStopTests(BrowserFixture fx)
{
    [Theory]
    [InlineData(1366, 800)]
    [InlineData(390, 844)]
    public async Task StopSitsInTheReadyPanelOnlyAndAnswersEsc(int width, int height)
    {
        var (ctx, page, errors) = await fx.OpenAsync(width, height);
        try
        {
            // every view of the Run page: a head skill, a brain, one joint, the lying-flat sweeps
            foreach (var view in new[] { "/", "/?do=brain", "/?do=jog", "/?posture=lying&do=sweeps" })
            {
                await page.GotoAsync(BrowserFixture.BaseUrl + view, new() { WaitUntil = WaitUntilState.NetworkIdle });
                var stop = page.Locator(".ready .estop__btn");
                await stop.WaitForAsync();
                Assert.True(await stop.IsVisibleAsync(), $"[{view}] the real STOP is not visible");
                Assert.True(await stop.IsEnabledAsync(), $"[{view}] the real STOP is never disabled");
                Assert.Equal(1, await page.Locator(".estop__btn").CountAsync());
                Assert.Equal(0, await page.Locator(".po-header .estop").CountAsync());
                Assert.Equal(0, await page.Locator(".hs-col--virtual .estop").CountAsync());
            }

            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.NetworkIdle });
            await page.Locator(".hs-col--virtual").WaitForAsync();
            await page.Keyboard.PressAsync("Escape");
            await page.Locator(".ready .estop__toast").WaitForAsync(new() { Timeout = 10_000 });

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

using Deque.AxeCore.Commons;
using Deque.AxeCore.Playwright;
using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

[Collection("browser")]
public sealed class AuthUiTests(BrowserFixture fx)
{
    private const string LoginMetricsScript = """
        () => {
          const buttons = [...document.querySelectorAll('button, .rz-button')];
          const raw = [...document.querySelectorAll('button:not(.rz-button), input:not([type=hidden]), select, textarea')]
            .map(e => e.outerHTML.slice(0, 80));
          const h1s = [...document.querySelectorAll('h1')].map(e => e.textContent.trim());
          return {
            h1Count: h1s.length,
            h1Text: h1s[0] || '',
            buttonCount: buttons.length,
            buttonText: buttons[0] ? buttons[0].textContent.trim() : '',
            navCount: document.querySelectorAll('nav').length,
            headerCount: document.querySelectorAll('.po-header').length,
            cardCount: document.querySelectorAll('.po-card').length,
            paraCount: document.querySelectorAll('p').length,
            scrollWidth: document.documentElement.scrollWidth,
            clientWidth: document.documentElement.clientWidth,
            raw: raw.join(' | '),
          };
        }
        """;

    /// <summary>R9 + R4: /login renders only the title and one Microsoft RadzenButton; authenticated header shows user email.</summary>
    [Fact]
    public async Task LoginPageIsMinimalAndAuthenticatedHeaderShowsUserEmail()
    {
        foreach (var (width, height) in new[] { (1366, 800), (390, 844) })
        {
            var (ctx, page, errors) = await fx.OpenAsync(width, height);
            try
            {
                await page.GotoAsync(BrowserFixture.BaseUrl + "/login", new() { WaitUntil = WaitUntilState.NetworkIdle });
                await page.Locator("[data-test='login-microsoft']").WaitForAsync(new() { Timeout = 30000 });

                var m = await page.EvaluateAsync<LoginMetrics>(LoginMetricsScript);
                Assert.Equal(1, m.H1Count);
                Assert.Equal("PoRobotTrain", m.H1Text);
                Assert.Equal(1, m.ButtonCount);
                Assert.Equal("Sign in with Microsoft", m.ButtonText);
                Assert.Equal(0, m.NavCount);
                Assert.Equal(0, m.HeaderCount);
                Assert.Equal(0, m.CardCount);
                Assert.Equal(0, m.ParaCount);
                Assert.True(m.ScrollWidth <= m.ClientWidth, $"[/login@{width}] overflow {m.ScrollWidth} > {m.ClientWidth}");
                Assert.Equal(string.Empty, m.Raw);

                var axe = await page.RunAxe(new AxeRunOptions { RunOnly = new RunOnlyOptions { Type = "rule", Values = ["color-contrast"] } });
                Assert.Empty(axe.Violations);
                Assert.Empty(errors);

                await page.GotoAsync(BrowserFixture.BaseUrl + "/");
                var email = page.Locator("[data-test='user-email']");
                await Assertions.Expect(email).ToBeVisibleAsync(new() { Timeout = 30000 });
                await Assertions.Expect(email).ToHaveTextAsync("operator@localhost");
                var overflow = await page.EvaluateAsync<bool>("() => document.documentElement.scrollWidth > document.documentElement.clientWidth");
                Assert.False(overflow, $"[/@{width}] horizontal overflow with user email in header");
                Assert.Empty(errors);
            }
            finally
            {
                await ctx.CloseAsync();
            }
        }
    }

    public sealed class LoginMetrics
    {
        public int H1Count { get; set; }
        public string H1Text { get; set; } = "";
        public int ButtonCount { get; set; }
        public string ButtonText { get; set; } = "";
        public int NavCount { get; set; }
        public int HeaderCount { get; set; }
        public int CardCount { get; set; }
        public int ParaCount { get; set; }
        public double ScrollWidth { get; set; }
        public double ClientWidth { get; set; }
        public string Raw { get; set; } = "";
    }
}

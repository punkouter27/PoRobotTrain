using Deque.AxeCore.Commons;
using Deque.AxeCore.Playwright;
using Microsoft.Playwright;

namespace PoRobotTrain.E2EUI;

[Collection("browser")]
public sealed class EveryRouteTests(BrowserFixture fx)
{
    private const string MetricsScript = """
        () => {
          const r = s => { const e = document.querySelector(s); if (!e) return null; const b = e.getBoundingClientRect();
                           return { x: b.x, y: b.y + scrollY, right: b.right, bottom: b.bottom + scrollY }; };
          const raw = [...document.querySelectorAll('button:not(.rz-button), input:not([type=hidden]), select, textarea')]
            .filter(e => !e.closest('.rz-slider, .rz-dropdown, .rz-numeric, .rz-chkbox, .rz-fileupload') && !e.classList.contains('rz-textbox'))
            .map(e => e.outerHTML.slice(0, 80));
          const stamp = document.querySelector('.po-stamp');
          const ui = document.getElementById('blazor-error-ui');
          const blazorError = !!ui && getComputedStyle(ui).display !== 'none';
          const de = document.documentElement, m = document.querySelector('.po-main');
          const cw = de.clientWidth;
          const wide = [...document.querySelectorAll('body *')].filter(e => e.getBoundingClientRect().right > cw + 0.5)
            .slice(-4).map(e => `${e.tagName.toLowerCase()}.${String(e.className).trim().replace(/\s+/g, '.')} (right ${Math.round(e.getBoundingClientRect().right)})`);
          return { title: r('.po-title'), stamp: r('.po-stamp'), main: r('.po-main'), stampText: stamp ? stamp.textContent : '',
                   h1: document.querySelectorAll('h1').length, footerStamp: !!document.querySelector('footer .po-stamp'), blazorError, wide: wide.join(' | '), scrollHeight: de.scrollHeight, clientHeight: de.clientHeight, mainOver: m ? m.scrollHeight - m.clientHeight : 0,
                   scrollWidth: document.documentElement.scrollWidth, clientWidth: document.documentElement.clientWidth, raw: raw.join(' | ') };
        }
        """;

    public static TheoryData<string> Routes()
    {
        var data = new TheoryData<string>();
        foreach (var route in new[] { "/", "/?do=brain", "/?do=jog", "/?posture=lying", "/?posture=lying&do=sweeps", "/?do=library", "/?do=library&type=brains", "/system", "/diag", "/no-such-page" })
        {
            data.Add(route);
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Routes))]
    public async Task RouteHasChromeNoOverlapNoRawControlsAndPassesContrast(string route)
    {
        // Full engineering UI is always on across desktop (1366, 1920) and mobile (390).
        foreach (var (width, height) in new[] { (1366, 800), (390, 844), (1920, 945) })
        {
            var (ctx, page, errors) = await fx.OpenAsync(width, height);
            try
            {
                await page.GotoAsync(BrowserFixture.BaseUrl + route, new() { WaitUntil = WaitUntilState.NetworkIdle });
                await page.Locator(".po-main").WaitForAsync(new() { Timeout = 30000 });
                // wait (explicit timeout) until the routed page's heading is there (the pages render after the first status poll)
                await page.Locator(".po-main h1").First.WaitForAsync(new() { Timeout = 30000 });
                await page.WaitForTimeoutAsync(1500);

                var m = await page.EvaluateAsync<Metrics>(MetricsScript);

                Assert.NotNull(m.Title);
                Assert.True(m.Title!.X < width / 3.0 && m.Title.Y < 60, $"[{route}@{width}] title not top-left: {m.Title.X},{m.Title.Y}");
                Assert.Matches(@"^v\d{6}$", m.StampText.Trim());
                Assert.True(m.Stamp!.Right > width - 80, $"[{route}@{width}] stamp not right-aligned: right={m.Stamp.Right}");
                Assert.True(m.Stamp.Y >= m.Main!.Bottom - 1, $"[{route}@{width}] stamp ({m.Stamp.Y}) is not after the content (main bottom {m.Main.Bottom})");
                Assert.True(m.ScrollWidth <= m.ClientWidth, $"[{route}@{width}] sideways scroll: {m.ScrollWidth} > {m.ClientWidth}; widest: {m.Wide}");
                Assert.True(m.Raw.Length == 0, $"[{route}@{width}] raw form controls (use Radzen): " + m.Raw);
                Assert.True(m.H1 == 1, $"[{route}@{width}] expected exactly one h1, found {m.H1}");
                Assert.True(m.FooterStamp, $"[{route}@{width}] the version stamp must sit in the <footer>");
                Assert.False(m.BlazorError, $"[{route}@{width}] #blazor-error-ui is showing (unhandled WASM exception)");
                if (width == 1920)
                {
                    Assert.True(m.ScrollHeight <= m.ClientHeight,
                        $"[{route}@1920x945] outer shell overflows viewport: page {m.ScrollHeight}/{m.ClientHeight}");
                }
                if (BrowserFixture.ShotDir is { } dir)
                {
                    var name = route.Trim('/').Replace('/', '-').Replace('?', '-').Replace('&', '-').Replace('=', '-') is { Length: > 0 } n ? n : "home";
                    await page.ScreenshotAsync(new() { Path = Path.Combine(dir, $"{name}-{width}.png"), FullPage = true });
                }

                var axe = await page.RunAxe(new AxeRunOptions { RunOnly = new RunOnlyOptions { Type = "rule", Values = ["color-contrast"] } });
                Assert.True(axe.Violations.Length == 0,
                    $"[{route}@{width}] " + string.Join("; ", axe.Violations.SelectMany(v => v.Nodes.Select(n => string.Join(" ", n.Target) + " " + n.Any.FirstOrDefault()?.Message))));
                Assert.True(errors.Count == 0, $"[{route}@{width}] " + string.Join(" | ", errors));
            }
            finally
            {
                await ctx.CloseAsync();
            }
        }
    }

    /// <summary>Old addresses (before the single Run page layout, consolidated Library, and removed Sim Lab, 2026-12-07)
    /// land on the view that holds them now.</summary>
    [Fact]
    public async Task OldAddressesRedirectToTheirPage()
    {
        var (ctx, page, errors) = await fx.OpenAsync(1366, 800);
        try
        {
            foreach (var (from, to) in new[] { ("/skills", "/?do=library"), ("/skills?type=brains", "/?do=library&type=brains"),
                ("/library?x=1", "/?do=library&x=1"), ("/robot-health", "/system"), ("/walk", "/"), ("/lab", "/"), ("/motions", "/"),
                ("/stand", "/?do=jog"), ("/bringup", "/?do=brain"), ("/lying", "/?posture=lying"), ("/brains", "/?do=library&type=brains"),
                ("/lab/compare", "/?do=brain"), ("/setup", "/system"), ("/r1", "/?do=brain"), ("/r1?do=jog", "/?do=jog"),
                ("/r1?posture=lying&do=sweeps", "/?posture=lying&do=sweeps") })
            {
                await page.GotoAsync(BrowserFixture.BaseUrl + from);
                await page.WaitForURLAsync(BrowserFixture.BaseUrl + to, new() { Timeout = 30000 });
                await page.Locator(".po-main h1").First.WaitForAsync(new() { Timeout = 30000 });
            }
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }

    /// <summary>A reason block (<c>.why</c>) or a status row can carry an absolute path: the gate's fail-closed
    /// message on a clone without PoPunkouterSoftware beside it (CI). It must wrap, never widen the page.</summary>
    [Fact]
    public async Task ReasonBlockWrapsAnUnbreakablePathInsteadOfWideningThePage()
    {
        var (ctx, page, errors) = await fx.OpenAsync(390, 844);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.NetworkIdle });
            await page.Locator(".po-main h1").First.WaitForAsync(new() { Timeout = 30000 });
            await page.EvaluateAsync("""
                () => {
                  const main = document.querySelector('.po-main');
                  const path = '/home/runner/work/PoRobotTrain/PoPunkouterSoftware/docs/unite/training-envelope.json is absent (no PoPunkouterSoftware/docs/unite next to this repo)';
                  const why = document.createElement('div');
                  why.className = 'why';
                  why.textContent = path;
                  main.appendChild(why);
                  const row = document.createElement('div');
                  row.className = 'bench-row';
                  const pill = document.createElement('span');
                  pill.className = 'po-pill';
                  pill.textContent = 'OLD';
                  const detail = document.createElement('span');
                  detail.className = 'po-muted';
                  detail.textContent = path;
                  row.append(pill, detail);
                  main.appendChild(row);
                }
                """);
            var width = await page.EvaluateAsync<int[]>("() => [document.documentElement.scrollWidth, document.documentElement.clientWidth]");
            Assert.True(width[0] <= width[1], $"an unbreakable path widened the page: {width[0]} > {width[1]}");
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }

    private const string GpuScript = """
        async () => {
          const gl = document.createElement('canvas').getContext('webgl2');
          const dbg = gl && gl.getExtension('WEBGL_debug_renderer_info');
          let adapter = false;
          if (navigator.gpu) { try { adapter = !!(await navigator.gpu.requestAdapter()); } catch (e) { adapter = false; } }
          const badge = document.querySelector('.twin-badge');
          return { webGl2: !!gl, renderer: gl ? String(gl.getParameter(dbg ? dbg.UNMASKED_RENDERER_WEBGL : gl.RENDERER)) : '',
                   gpuApi: 'gpu' in navigator, gpuAdapter: adapter, badge: badge ? badge.textContent.trim() : '' };
        }
        """;

    /// <summary>The 3D virtual robot starts a GPU backend: WebGL2 always; when headed (hardware acceleration) the
    /// browser must also hand out a WebGPU adapter. The app's own badge says which backend it chose.</summary>
    [Fact]
    public async Task VirtualRobotStartsAGpuBackend()
    {
        var (ctx, page, errors) = await fx.OpenAsync(1366, 800);
        try
        {
            await page.GotoAsync(BrowserFixture.BaseUrl + "/", new() { WaitUntil = WaitUntilState.NetworkIdle });
            await page.Locator(".twin-badge").First.WaitForAsync(new() { Timeout = 60000 });
            var g = await page.EvaluateAsync<Gpu>(GpuScript);
            Assert.True(g.WebGl2, "no WebGL2 context");
            Assert.Matches("^(WebGPU|WebGL2) ", g.Badge);
            if (BrowserFixture.Headed)
            {
                Assert.True(g.GpuApi && g.GpuAdapter, $"headed run without a WebGPU adapter (renderer {g.Renderer})");
            }
            if (BrowserFixture.ShotDir is { } dir)
            {
                var info = $"badge={g.Badge}\nrenderer={g.Renderer}\nwebgpuAdapter={g.GpuAdapter}\nheaded={BrowserFixture.Headed}\n";
                await File.WriteAllTextAsync(Path.Combine(dir, "gpu.txt"), info);
                await page.Locator(".twin-canvas").First.ScreenshotAsync(new() { Path = Path.Combine(dir, "virtual-robot.png") });
            }
            Assert.True(errors.Count == 0, string.Join(" | ", errors));
        }
        finally
        {
            await ctx.CloseAsync();
        }
    }

    public sealed class Gpu
    {
        public bool WebGl2 { get; set; }
        public string Renderer { get; set; } = "";
        public bool GpuApi { get; set; }
        public bool GpuAdapter { get; set; }
        public string Badge { get; set; } = "";
    }

    public sealed class Box
    {
        public double X { get; set; }
        public double Y { get; set; }
        public double Right { get; set; }
        public double Bottom { get; set; }
    }

    public sealed class Metrics
    {
        public Box? Title { get; set; }
        public Box? Stamp { get; set; }
        public Box? Main { get; set; }
        public string StampText { get; set; } = "";
        public int H1 { get; set; }
        public bool FooterStamp { get; set; }
        public bool BlazorError { get; set; }
        public string Wide { get; set; } = "";
        public double ScrollHeight { get; set; }
        public double ClientHeight { get; set; }
        public double MainOver { get; set; }
        public double ScrollWidth { get; set; }
        public double ClientWidth { get; set; }
        public string Raw { get; set; } = "";
    }
}

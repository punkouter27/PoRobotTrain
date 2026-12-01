using Microsoft.JSInterop;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>
/// Shared UI state: preferences (localStorage) and a single adaptive /api/robot/status poll
/// shared by the header and all operator pages.
/// </summary>
public sealed class UiState(IJSRuntime js, RobotApiClient api) : IAsyncDisposable
{
    public event Action? Changed;

    public bool Loaded { get; private set; }
    public bool Advanced { get; private set; }

    /// <summary>Last skill used, and its size (deg).</summary>
    public string LastSkill { get; private set; } = "hold_centre";
    public double LastSize { get; private set; } = 10.0;

    /// <summary>"builtin" (headless MuJoCo stand twin) or "unreal" (the UE5 twin through URLab).</summary>
    public string Engine { get; private set; } = "builtin";

    public bool TourOpen { get; set; }
    public RobotStatusDto? Status { get; private set; }
    public bool Online { get; private set; }
    public string ChatSession { get; } = "blazor-" + Guid.NewGuid().ToString("N")[..8];

    public bool RealConnected => Status?.RealConnected ?? false;

    /// <summary>Preview target for "Play on twin".</summary>
    public string PreviewTarget => Engine == "unreal" ? "urlab" : "sim";

    /// <summary>Play target for poses, motions and modes.</summary>
    public string PlayTarget => Engine == "unreal" ? "urlab" : "practice";

    private readonly List<TimeSpan> _pollLeases = [];
    private CancellationTokenSource? _cts;

    public async Task InitAsync()
    {
        if (Loaded)
        {
            return;
        }
        Advanced = await GetAsync("po.advanced") == "1";
        LastSkill = await GetAsync("po.skill") is { Length: > 0 } sk ? sk : LastSkill;
        LastSize = double.TryParse(await GetAsync("po.size"), System.Globalization.NumberStyles.Float,
            System.Globalization.CultureInfo.InvariantCulture, out var sz) && sz is >= 1 and <= 30 ? sz : LastSize;
        Engine = await GetAsync("po.engine") == "unreal" ? "unreal" : "builtin";
        var tourDone = await GetAsync("po.tour") == "done";
        TourOpen = !tourDone;
        Loaded = true;
        _cts = new CancellationTokenSource();
        _ = PollLoopAsync(_cts.Token);
        Changed?.Invoke();
    }

    /// <summary>Request a faster poll cadence while an active page is mounted; dispose on page unload.</summary>
    public IDisposable RequestFastPoll(TimeSpan interval)
    {
        _pollLeases.Add(interval);
        return new PollLease(this, interval);
    }

    public async Task RefreshNowAsync(CancellationToken ct = default)
    {
        try
        {
            Status = await api.GetStatusAsync(ct);
            Online = Status is not null;
        }
        catch (Exception ex) when (ex is HttpRequestException or TaskCanceledException or System.Text.Json.JsonException)
        {
            Online = false;
        }
        Changed?.Invoke();
    }

    public async Task SetAdvancedAsync(bool on)
    {
        Advanced = on;
        await SetAsync("po.advanced", on ? "1" : "0");
        Changed?.Invoke();
    }

    public async Task SetSkillAsync(string skill, double size)
    {
        LastSkill = skill;
        LastSize = size;
        await SetAsync("po.skill", skill);
        await SetAsync("po.size", size.ToString(System.Globalization.CultureInfo.InvariantCulture));
        Changed?.Invoke();
    }

    public async Task SetEngineAsync(string engine)
    {
        Engine = engine == "unreal" ? "unreal" : "builtin";
        await SetAsync("po.engine", Engine);
        Changed?.Invoke();
    }

    public async Task FinishTourAsync()
    {
        TourOpen = false;
        await SetAsync("po.tour", "done");
        Changed?.Invoke();
    }

    public void OpenTour()
    {
        TourOpen = true;
        Changed?.Invoke();
    }

    private TimeSpan CurrentPollInterval =>
        _pollLeases.Count > 0 ? _pollLeases.Min() : TimeSpan.FromSeconds(2);

    private async Task PollLoopAsync(CancellationToken ct)
    {
        while (!ct.IsCancellationRequested)
        {
            await RefreshNowAsync(ct);
            try
            {
                await Task.Delay(CurrentPollInterval, ct);
            }
            catch (OperationCanceledException)
            {
                break;
            }
        }
    }

    private async Task<string?> GetAsync(string key)
    {
        try
        {
            return await js.InvokeAsync<string?>("localStorage.getItem", key);
        }
        catch (JSException)
        {
            return null;
        }
    }

    private async Task SetAsync(string key, string value)
    {
        try
        {
            await js.InvokeVoidAsync("localStorage.setItem", key, value);
        }
        catch (JSException)
        {
        }
    }

    public ValueTask DisposeAsync()
    {
        _cts?.Cancel();
        return ValueTask.CompletedTask;
    }

    private sealed class PollLease(UiState owner, TimeSpan interval) : IDisposable
    {
        private bool _disposed;
        public void Dispose()
        {
            if (!_disposed)
            {
                _disposed = true;
                owner._pollLeases.Remove(interval);
            }
        }
    }
}

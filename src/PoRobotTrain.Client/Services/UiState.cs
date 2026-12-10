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

    /// <summary>Last skill used, and its size (deg).</summary>
    public string LastSkill { get; private set; } = "neck_turn";
    public double LastSize { get; private set; } = 10.0;

    public RobotStatusDto? Status { get; private set; }
    public bool Online { get; private set; }

    public bool RealConnected => Status?.RealConnected ?? false;

    /// <summary>Robot code currency reported by RobotCodeRow (null = unknown, false = outdated, true = current).</summary>
    public bool? RobotCodeCurrent { get; private set; }
    public bool RobotCodeOutdated => RealConnected && RobotCodeCurrent == false;

    /// <summary>When true, orbiting or zooming one 3D viewport mirrors the camera pose onto sibling 3D viewports.</summary>
    public bool SyncCameras { get; private set; } = true;

    /// <summary>Recent live telemetry samples for Step 1 sparklines (newest last, capped at 60 points).</summary>
    public IReadOnlyList<double> BatteryHistory => _batteryHistory;
    public IReadOnlyList<int> TempHistory => _tempHistory;

    /// <summary>Session run timeline (newest first, capped at 25 entries).</summary>
    public IReadOnlyList<RunHistoryItem> RunHistory => _runHistory;

    private readonly List<double> _batteryHistory = [];
    private readonly List<int> _tempHistory = [];
    private readonly List<RunHistoryItem> _runHistory = [];
    private DateTimeOffset _lastHistorySample = DateTimeOffset.MinValue;
    private readonly List<TimeSpan> _pollLeases = [];
    private CancellationTokenSource? _cts;

    public sealed record RunHistoryItem(
        DateTimeOffset At,
        string Behaviour,
        string Target,
        bool Ok,
        string Detail,
        int? PeakTempC = null,
        double? BusV = null);

    public async Task InitAsync()
    {
        if (Loaded)
        {
            return;
        }
        LastSkill = await GetAsync("po.skill") is { Length: > 0 } sk ? sk : LastSkill;
        LastSize = double.TryParse(await GetAsync("po.size"), System.Globalization.NumberStyles.Float,
            System.Globalization.CultureInfo.InvariantCulture, out var sz) && sz is >= 1 and <= 30 ? sz : LastSize;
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
            // Ask for the skills block only when it changed; reuse the last one otherwise (/status polls at ~3 Hz).
            var s = await api.GetStatusAsync(Status?.SkillsVersion, ct);
            Status = s is { Skills: null } && Status?.Skills is { } held && s.SkillsVersion == Status.SkillsVersion
                ? s with { Skills = held }
                : s;
            Online = Status is not null;
            SampleTelemetryHistory();
        }
        catch (Exception ex) when (ex is HttpRequestException or TaskCanceledException or System.Text.Json.JsonException)
        {
            Online = false;
        }
        Changed?.Invoke();
    }

    public void SetRobotCodeState(bool? current)
    {
        if (RobotCodeCurrent == current)
        {
            return;
        }
        RobotCodeCurrent = current;
        Changed?.Invoke();
    }

    public void SetSyncCameras(bool sync)
    {
        if (SyncCameras == sync)
        {
            return;
        }
        SyncCameras = sync;
        Changed?.Invoke();
    }

    public void RecordRun(string behaviour, string target, bool ok, string detail)
    {
        var real = Status?.Telemetry?.GetValueOrDefault("real");
        _runHistory.Insert(0, new RunHistoryItem(DateTimeOffset.Now, behaviour, target, ok, detail, real?.MaxTempC, real?.BusV));
        if (_runHistory.Count > 25)
        {
            _runHistory.RemoveRange(25, _runHistory.Count - 25);
        }
        Changed?.Invoke();
    }

    private void SampleTelemetryHistory()
    {
        var real = RealConnected ? Status?.Telemetry?.GetValueOrDefault("real") : null;
        if (real is null)
        {
            return;
        }
        var now = DateTimeOffset.UtcNow;
        if (now - _lastHistorySample < TimeSpan.FromSeconds(1.5))
        {
            return;
        }
        _lastHistorySample = now;
        if (real.BusV is { } bv && bv > 0)
        {
            _batteryHistory.Add(bv);
            if (_batteryHistory.Count > 60)
            {
                _batteryHistory.RemoveAt(0);
            }
        }
        if (real.MaxTempC is { } mt)
        {
            _tempHistory.Add(mt);
            if (_tempHistory.Count > 60)
            {
                _tempHistory.RemoveAt(0);
            }
        }
    }

    public async Task SetSkillAsync(string skill, double size)
    {
        LastSkill = skill;
        LastSize = size;
        await SetAsync("po.skill", skill);
        await SetAsync("po.size", size.ToString(System.Globalization.CultureInfo.InvariantCulture));
        Changed?.Invoke();
    }

    private TimeSpan CurrentPollInterval
    {
        get
        {
            if (_pollLeases.Count == 0)
            {
                return TimeSpan.FromSeconds(2);
            }
            var lease = _pollLeases.Min();
            // Full fast cadence while a job is active or while the R1 is connected (live 10 Hz joint stream);
            // ease to 700 ms only while idle and disconnected so polling stays quiet.
            return string.IsNullOrEmpty(Status?.Job) && !RealConnected && lease < TimeSpan.FromMilliseconds(700)
                ? TimeSpan.FromMilliseconds(700)
                : lease;
        }
    }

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

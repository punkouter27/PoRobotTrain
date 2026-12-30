using System.Globalization;
using Microsoft.AspNetCore.Components;
using PoRobotTrain.Client.Features.Dashboard;
using PoRobotTrain.Client.Features.Dashboard.Twin;
using PoRobotTrain.Client.Services;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Features.Bench;

public partial class BrainStagePanel
{
    /// <summary>The brain picked in the Run page's dropdown (its library path).</summary>
    [Parameter] public string? BrainPath { get; set; }

    /// <summary>Virtual 3D environment: "stand", "lying" (supine), or "field".</summary>
    [Parameter] public string Environment { get; set; } = BehaviourCatalog.Stand;

    /// <summary>Optional joint to highlight inside Step 3's manual joint controls.</summary>
    [Parameter] public string? Joint { get; set; }

    /// <summary>The Run page's grouped behaviour dropdown, drawn at the top of Step 2.</summary>
    [Parameter] public RenderFragment? Picker { get; set; }

    /// <summary>Embedded behaviour library (Head skills &amp; Whole-body brains) rendered inside Step 2.</summary>
    [Parameter] public RenderFragment? Library { get; set; }

    /// <summary>Syncs Step 3's Copied state when a brain is copied from the Behaviour Library.</summary>
    [Parameter] public string? CopiedBrainPath { get; set; }

    [Parameter] public string? CopiedBrainStage { get; set; }

    [Parameter] public int CopiedBrainSeq { get; set; }

    /// <summary>Notifies parent of the currently selected bring-up stage so the Library uses the active stage.</summary>
    [Parameter] public EventCallback<string?> OnStageChanged { get; set; }

    private static readonly string[] Axes = ["vx", "vy", "wz"];
    private static readonly double[] GainScales = [0.25, 0.50, 0.75, 1.00];

    private Twin3DView? _virtualTwin;
    private TwinPreview? _manualPreview;
    private TwinFeedback _manualFeedback = TwinFeedback.Empty;
    private int _lastCopiedSeq;
    private UniteLibraryDto? _lib;
    private GateStatusDto? _gate;
    private UniteRunsDto? _runs;
    private BringupReportsDto? _reports;
    private BringupReportDto? _report;
    private string? _path;
    private string? _stage;
    private string? _confirm;
    private string? _log;
    private string? _note;
    private string? _gateError;
    private string? _msg;
    private bool _msgOk = true;
    private bool _msgReal;
    private string? _copied;
    private bool _previewedOk;
    private bool _observedOk;
    private bool _reviewOpen;
    private bool _ghost;
    private bool _jogOpen;
    private string? _virtTab;
    private bool _autoFetchCompare = true;
    private bool _replayActive;
    private bool _replayPlaying;
    private bool _replayAlignLag;
    private int _replayFrame;
    private CancellationTokenSource? _replayCts;
    private string? _reportMsg;
    private bool _reportOk = true;
    private bool _busy;
    private bool _lastObserve;
    private DateTimeOffset? _observedAt;
    private string _scope = "all";
    private double _gainScale = 1.0;
    private bool _useBalanceHold;
    private string? _balanceBrainPath;
    private double _balanceHoldS = 3.0;
    private string? _prevJob;
    private readonly double[] _cmd = [0, 0, 0];
    private double _duration = 10;

    private string BrainTitle => Brain is { } b ? BehaviourCatalog.FriendlyName(b) : "brain";
    private bool CommandsAllowed => Brain is { } b && (b.Posture != "standing" || _stage == "free");
    private bool HasLeftRightVy => Brain?.CommandMeaning?.GetValueOrDefault("vy") is { } m
        && m.Contains("left", StringComparison.OrdinalIgnoreCase)
        && m.Contains("right", StringComparison.OrdinalIgnoreCase);

    private string ReadinessSummary
    {
        get
        {
            var done = Steps.Count(s => s.Done);
            var next = Steps.FirstOrDefault(s => !s.Done);
            return done == 4
                ? "✓ Ready to activate (4/4)"
                : $"• Next: {next.Label} ({done}/4)";
        }
    }

    private string StageDryRunWhy => !Ui.RealConnected ? NotConnected
        : !HaveStage ? "Choose a brain first."
        : !_previewedOk ? "Preview it in Step 2 first."
        : !Copied ? $"Copies brain with {_stage} permit (2 h) and runs a 4 s no-power dry-run."
        : ObservedValid ? $"Staged & checked; valid for {CheckSecondsLeft}s. Click to re-check."
        : "Runs a 4 s no-power dry-run on live R1 sensors; sends nothing to the motors.";

    private IEnumerable<Option> StandingBalanceOptions =>
        (_lib?.Brains ?? [])
            .Where(b => b.Playable && b.Posture == "standing")
            .OrderBy(b => BehaviourCatalog.FriendlyName(b), StringComparer.OrdinalIgnoreCase)
            .Select(b => new Option($"{BehaviourCatalog.FriendlyName(b)} ({b.Name})", b.Path));
    private UniteBrainDto? SelectedBalanceBrain => _lib?.Brains?.FirstOrDefault(x => x.Path == _balanceBrainPath);
    private string? ActiveBalancePath => _useBalanceHold && _stage != "supine" && !string.IsNullOrWhiteSpace(_balanceBrainPath) ? _balanceBrainPath : null;

    private static string PhaseLabel(string? phase) => phase switch
    {
        "ramp" => "RAMPING TO START POSE",
        "balance_pre" => "BALANCE HOLD (PRE)",
        "blend_in" => "BLENDING TO SKILL",
        "skill" => "SKILL ACTIVE",
        "blend_out" => "BLENDING TO BALANCE",
        "balance_post" => "BALANCE HOLD (POST)",
        _ => "ON R1",
    };

    private static readonly (string Id, string Label, string Detail)[] ScopePresets =
    [
        ("all", "All 26 joints", "The complete UNITE policy output"),
        ("left-arm", "Left arm only", "Only the five left-arm joints receive policy targets"),
        ("right-arm", "Right arm only", "Only the five right-arm joints receive policy targets"),
        ("arms", "Both arms", "Only the ten arm joints receive policy targets"),
    ];

    private static RobotJsonContext Ctx => RobotJsonContext.Default;

    private static string F(double v, string fmt) => v.ToString(fmt, CultureInfo.InvariantCulture);

    private sealed record Option(string Text, string Value);

    private static string PostureBadge(string posture) => posture switch
    {
        "gantry" => "On stand",
        "supine" => "Lying down",
        _ => "Hold standing",
    };

    private TelemetryReadoutDto? Virtual => Ui.Status?.Telemetry?.GetValueOrDefault("virtual");

    private TelemetryReadoutDto? Real => Ui.Status?.Telemetry?.GetValueOrDefault("real");

    private FidelityReplayDto? ActiveReplay => _report?.Fidelity?.Replay;

    private int ReplayRealIndex
    {
        get
        {
            if (ActiveReplay?.T is not { Count: >= 2 } times)
            {
                return 0;
            }
            var idx = Math.Clamp(_replayFrame, 0, times.Count - 1);
            if (!_replayAlignLag || _report?.Fidelity is not { } fid || Math.Abs(fid.LagMs) < 1.0)
            {
                return idx;
            }
            var dtS = (times[^1] - times[0]) / Math.Max(1, times.Count - 1);
            var shift = dtS > 1e-4 ? (int)Math.Round(fid.LagMs / 1000.0 / dtS) : 0;
            return Math.Clamp(idx + shift, 0, times.Count - 1);
        }
    }

    private double[]? VirtualDisplayQ => _replayActive && ActiveReplay?.SimQDeg is { Count: > 0 } sim && _replayFrame < sim.Count
        ? sim[_replayFrame]
        : Virtual?.QDeg;

    private double[]? RealDisplayQ => _replayActive && ActiveReplay?.RealQDeg is { Count: > 0 } real && ReplayRealIndex < real.Count
        ? real[ReplayRealIndex]
        : Real?.QDeg;

    private double[]? RealGhostQ => _replayActive && ActiveReplay?.SimQDeg is { Count: > 0 } sim && _replayFrame < sim.Count
        ? sim[_replayFrame]
        : (_ghost ? Virtual?.QDeg : null);

    private string ReplayTimeLabel => ActiveReplay?.T is { Count: > 0 } ts
        ? $"{F(ts[Math.Clamp(_replayFrame, 0, ts.Count - 1)], "0.00")} s / {F(ts[^1], "0.00")} s"
        : "0.00 s";

    private static string FidelityPillClass(int score) => score >= 80 ? "po-pill--ok" : score >= 65 ? "po-pill--warn" : "po-pill--bad";

    private static string CausePillClass(string cause) => cause switch
    {
        "good" => "po-pill--ok",
        "phase lag" => "po-pill--blue",
        "undershoot" or "overshoot" or "static offset" => "po-pill--warn",
        _ => "po-pill--bad",
    };

    private static string PrettyJoint(string name) =>
        CultureInfo.InvariantCulture.TextInfo.ToTitleCase(name.Replace("_joint", string.Empty).Replace('_', ' ').ToLowerInvariant());

    private static (string Pill, string PillClass, string Headline, string Detail) RunVerdict(BringupReportDto r)
    {
        var motorsOk = r.MotorTracking is not { } mt || (mt.GuardPct <= 25 && mt.ActiveRmsDeg <= 10.0);
        if (r.Tripped)
        {
            return ("STOPPED", "po-pill--bad", "Safety stop during run", "Motors turned off automatically for safety. Open Technical details below to see why.");
        }
        if (motorsOk && r.SimRealDiff?.Ok == true)
        {
            return ("PASSED", "po-pill--ok", "Robot moved as expected", "Motors followed commands cleanly and stayed within 5° of the virtual preview.");
        }
        if (motorsOk && r.Fidelity is { ShapeCorr: >= 0.70, LagAdjustedRmsDeg: <= 6.0 } fid && Math.Abs(fid.LagMs) >= 100)
        {
            return ("GOOD MOTION", "po-pill--ok", "Robot moved as expected (slight timing delay)", $"Motors tracked cleanly and matched the virtual shape, just ~{Math.Abs(fid.LagMs) / 1000.0:0.0} s behind the preview.");
        }
        if (motorsOk && r.Fidelity is { ShapeCorr: >= 0.70 })
        {
            return ("MOSTLY GOOD", "po-pill--warn", "Motors OK — minor difference vs preview", "Motors followed commands cleanly, with small size or timing differences from the virtual preview.");
        }
        if (motorsOk)
        {
            return ("CHECK MOTION", "po-pill--warn", "Motors OK — motion differed from preview", "Motors tracked smoothly with no faults, but moved differently from the virtual preview (e.g. opposite side or different command).");
        }
        return ("CHECK JOINTS", "po-pill--warn", "Motors had trouble following commands", "One or more joints showed high error or hit safety clamps. Open Technical details below to inspect.");
    }

    private static bool MotorRowOk(BringupReportDto r) =>
        r.MotorTracking is { } m && m.GuardPct <= 25 && m.ActiveRmsDeg <= 10.0;

    private static string MotorRowText(BringupReportDto r) =>
        r.MotorTracking is { } m
            ? $"avg {m.ActiveRmsDeg:0.0}° off · {m.GuardTicks} clamps"
            : "No motor telemetry in log";

    private static (string Label, string Class) PreviewRowPill(BringupReportDto r) =>
        r.SimRealDiff?.Ok == true ? ("MATCH", "po-pill--ok")
        : r.Fidelity is { ShapeCorr: >= 0.70, LagAdjustedRmsDeg: <= 6.0 } f && Math.Abs(f.LagMs) >= 100 ? ("DELAYED", "po-pill--blue")
        : r.Fidelity is { ShapeCorr: >= 0.70 } ? ("CLOSE", "po-pill--warn")
        : ("DIFF", "po-pill--warn");

    private static string PreviewRowText(BringupReportDto r) =>
        r.Fidelity is { } f
            ? $"{f.ShapeCorr * 100:0}% shape · {f.AmplitudeRatio * 100:0}% size" + (Math.Abs(f.LagMs) >= 100 ? $" · ~{Math.Abs(f.LagMs) / 1000.0:0.0}s delay" : string.Empty)
            : r.SimRealDiff is { } d
                ? $"largest gap {F(d.MaxDeg, "0.0")}° ({PrettyJoint(d.WorstJoint ?? string.Empty)})"
                : "Not compared yet";

    private bool CanRecordPass(BringupReportDto? r) =>
        CanReport && (r is null || (!r.Tripped && r.SimRealDiff?.Ok == true));

    private bool IsJob(string j) => string.Equals(Ui.Status?.Job, j, StringComparison.OrdinalIgnoreCase);

    private bool VirtualBusy => IsJob("stage_sim");

    private bool RealBusy => Ui.Status?.Job is { Length: > 0 } && !VirtualBusy;

    private bool Copied => HaveStage && _copied == ScopeRunKey;

    private bool StageAllowed => _stage is not null && (_gate?.Stages?.GetValueOrDefault(_stage)?.Allowed == true || _gate?.Stages?.GetValueOrDefault(_stage)?.Passed == true);

    private IEnumerable<(string Label, bool Done, bool Now)> Steps
    {
        get
        {
            var steps = new (string Label, bool Done)[]
            {
                ("Step 1 ready", Ui.RealConnected && _gate?.Preflight?.Complete == true),
                ("Previewed in 3D", _previewedOk),
                ("Copied to R1", Copied),
                ("No-power check", ObservedValid),
            };
            var first = Array.FindIndex(steps, s => !s.Done);
            return steps.Select((s, i) => (s.Label, s.Done, i == first));
        }
    }

    private bool NextIsPreview => HaveStage && !Busy && !_previewedOk;
    private bool NextIsCopy => HaveStage && !Busy && Ui.RealConnected && _previewedOk && !Copied;
    private bool NextIsObserve => HaveStage && !Busy && Ui.RealConnected && Copied && !ObservedValid;
    private bool NextIsActivate => HaveStage && !Busy && Ui.RealConnected && Copied && ObservedValid && _confirm?.Trim() == _stage;

    private string CopyWhy => !Ui.RealConnected ? NotConnected
        : !HaveStage ? "Choose a brain first."
        : !_previewedOk ? "Preview it in Step 2 first."
        : Copied ? $"Copied with a {_stage} permit (valid 2 h). Click again to re-copy."
        : $"Copies the brain onto the R1 with a {_stage} permit (valid 2 h). Nothing moves.";

    private string ObserveWhy => !Ui.RealConnected ? NotConnected
        : !HaveStage ? "Choose a brain first."
        : !_previewedOk ? "Preview it in Step 2 first."
        : !Copied ? "Click Copy to R1 first."
        : ObservedValid ? $"Checked with this scope; valid for {CheckSecondsLeft} more seconds."
        : "Reads live R1 state and runs the ONNX policy in shadow mode; nothing is sent to the motors.";

    private string PlayWhy => !Ui.RealConnected ? NotConnected
        : !HaveStage ? "Choose a brain first."
        : !_previewedOk ? "Preview it in Step 2 first."
        : !Copied ? "Click Copy to R1 first."
        : !ObservedValid ? $"Run Check (no power); the last check is {(CheckAgeSeconds < double.PositiveInfinity ? "expired" : "missing")}."
        : _confirm?.Trim() != _stage ? $"Type '{_stage}' in the box to enable activation ({ActiveJointSummary}, {_gainScale * 100:0}% gain)."
        : $"Ready: {BrainTitle} · {ActiveJointSummary} · {_gainScale * 100:0}% gain · {_duration:0} s.";

    private IEnumerable<Option> LogOptions => (_runs?.Logs ?? []).Where(l => l.Real).Select(l => new Option(l.Name, l.File));

    private UniteBrainDto? Brain => _lib?.Brains?.FirstOrDefault(x => x.Path == _path);

    private const string NotConnected = "Connect and verify the R1 in Step 1 first";

    private bool Busy => _busy || Ui.Status?.Job is not null;

    private bool HaveStage => _path is not null && _stage is not null;

    private bool CanReport => HaveStage && _log is not null && !Busy;

    private string ScopeRunKey => $"{_path}|{_stage}|{_scope}|{ActiveBalancePath ?? "none"}";
    private IEnumerable<JointSpec> ActiveSpecs => RobotJointCatalog.All.Where(IsActiveJoint);
    private string[] ActiveJointNames => ActiveSpecs.Select(j => j.Name).ToArray();
    private string ActiveJointSummary => _scope == "all"
        ? "all 26 joints"
        : $"{ActiveSpecs.Count()} joints · {ScopePresets.First(p => p.Id == _scope).Label.ToLowerInvariant()}";
    private double CheckAgeSeconds => _observedAt is { } at ? (DateTimeOffset.UtcNow - at).TotalSeconds : double.PositiveInfinity;
    private bool ObservedValid => _observedOk && CheckAgeSeconds < 300.0;
    private int CheckSecondsLeft => Math.Max(0, 300 - (int)Math.Floor(CheckAgeSeconds));
    private string WorstTrackingSummary(double[] rq, double[] previewQ)
    {
        string? worstName = null;
        var worstAbs = -1.0;
        var worstErr = 0.0;
        foreach (var j in ActiveSpecs)
        {
            var err = previewQ[j.PolicyIndex] - rq[j.PolicyIndex];
            var absErr = Math.Abs(err);
            if (absErr > worstAbs)
            {
                worstAbs = absErr;
                worstErr = err;
                worstName = j.DisplayLabel;
            }
        }
        return worstName is null
            ? ActiveJointSummary
            : $"max diff {worstErr:+0.0;-0.0;0.0}° ({worstName}) · {ActiveSpecs.Count()} joints";
    }

    private string? LastFailureAdvice
    {
        get
        {
            var r = Ui.Status?.Results.GetValueOrDefault("stage_real");
            if (r is not { Ok: false } || string.IsNullOrWhiteSpace(r.Reason))
            {
                return null;
            }
            if (Brain is not { } b)
            {
                return null;
            }
            if (r.Behaviour is { Length: > 0 } beh && beh.StartsWith("unite:", StringComparison.Ordinal))
            {
                var parts = beh.Split(':');
                if (parts.Length >= 3)
                {
                    if (!string.Equals(parts[1], b.Name, StringComparison.Ordinal))
                    {
                        return null;
                    }
                }
                else if (_gate?.LastStage is null)
                {
                    return null;
                }
            }
            var reason = r.Reason;
            if (reason.Contains("tracking error", StringComparison.OrdinalIgnoreCase))
            {
                return "A measured joint did not reach the command. Check for binding, limit contact, command direction, or a pose-sign calibration mismatch. The policy is now unpowered; rerun only the no-power check after inspection.";
            }
            if (reason.Contains("timed out", StringComparison.OrdinalIgnoreCase) || reason.Contains("stale", StringComparison.OrdinalIgnoreCase))
            {
                return "Live robot telemetry was not current enough for a safe run. Confirm the connection before repeating the no-power check.";
            }
            return reason;
        }
    }

    private string JobText => Ui.Status?.Job switch
    {
        "stage_sim" => "previewing…",
        "stage_real" => _lastObserve ? "checking (no power)…" : "running on R1…",
        null or "" => string.Empty,
        var j => $"busy: {j}",
    };

    private static string? FirstStage(GateStatusDto g) => g.StageList?.FirstOrDefault();

    private static bool MeasuredByFirstRun(GateStatusDto g, string key, bool ok) =>
        key == "sim_real_diff" && !ok && FirstStage(g) is { } first
        && g.Stages?.GetValueOrDefault(first) is { Allowed: true, Passed: false };

    private static string CheckLabel(string key) => key switch
    {
        "portable" or "posture_portable" => "Passed simulation tests",
        "calibration" => "Virtual robot calibrated against R1",
        "sim_real_diff" => "R1 run matches preview (within 5°)",
        "robot_ready" => "Robot-ready",
        _ => key,
    };

    private static string StageLabel(string stage) => stage switch
    {
        "gantry" => "gantry (stand)",
        "low_gain" => "low_gain (soft)",
        "supported_floor" => "supported_floor (held)",
        "free" => "free (floor)",
        "supine" => "supine (lying)",
        _ => stage,
    };

    private static string TeleLine(TelemetryReadoutDto? t) =>
        t is null ? "—" : $"{F(t.T ?? 0, "0.0")} s · {t.Phase ?? "—"} · {UiFormat.Age(t.AgeS)}";

    protected override async Task OnInitializedAsync()
    {
        Ui.Changed += OnChanged;
        _lib = (await Api.GetAsync("unite/brains", Ctx.UniteLibraryDto)).Value;
        _runs = (await Api.GetAsync("unite/runs", Ctx.UniteRunsDto)).Value;
        _reports = (await Api.GetAsync("bringup/reports", Ctx.BringupReportsDto)).Value;
    }

    protected override async Task OnParametersSetAsync()
    {
        if (BrainPath != _path)
        {
            _msg = null;
            await SelectAsync(BrainPath);
        }
        if (CopiedBrainSeq != _lastCopiedSeq)
        {
            _lastCopiedSeq = CopiedBrainSeq;
            if (_path is not null
                && string.Equals(CopiedBrainPath, _path, StringComparison.Ordinal)
                && string.Equals(CopiedBrainStage, _stage, StringComparison.Ordinal))
            {
                _copied = ScopeRunKey;
                _observedOk = false;
                _observedAt = null;
                _gate = (await Api.GetAsync("unite/gate?path=" + Uri.EscapeDataString(_path), Ctx.GateStatusDto)).Value ?? _gate;
            }
        }
    }

    private void OnChanged()
    {
        var prevJob = _prevJob;
        var job = Ui.Status?.Job;
        _prevJob = job; // update BEFORE Ui.RecordRun (which fires Ui.Changed synchronously)
        if (prevJob is "stage_sim" or "stage_real" && string.IsNullOrEmpty(job) && Ui.Status?.Results.GetValueOrDefault(prevJob) is { } done)
        {
            if (prevJob == "stage_sim" && done.Ok)
            {
                _previewedOk = true;
            }
            if (prevJob == "stage_real" && done.Ok && _lastObserve)
            {
                _observedOk = true;
                _observedAt = DateTimeOffset.UtcNow;
            }
            var targetLabel = prevJob == "stage_sim" ? "virtual" : _lastObserve ? "no-power check" : "real R1";
            Ui.RecordRun($"{BrainTitle} ({_stage})", targetLabel, done.Ok, done.Reason ?? "finished");
            var shouldAutoCompare = prevJob == "stage_real" && !_lastObserve && done.Ok && _autoFetchCompare && Ui.RealConnected && HaveStage;
            if (prevJob == "stage_real" && !_lastObserve)
            {
                _reviewOpen = true; // auto-open Compare & Record once a powered real run finishes
            }
            var what = prevJob == "stage_sim"
                ? "Virtual preview"
                : (_lastObserve ? "No-power check on R1" : "Real R1 stage");
            _msgOk = done.Ok;
            _msgReal = prevJob == "stage_real";
            _msg = done.Ok
                ? what + (prevJob == "stage_sim"
                    ? " finished cleanly — continue in Step 3."
                    : (_lastObserve
                        ? $" finished with no safety stop. Type '{_stage}' below when ready to activate."
                        : (shouldAutoCompare
                            ? " finished — auto-fetching log & comparing against virtual preview…"
                            : " finished. Open After the run above and click Fetch & Compare.")))
                : $"{what} stopped: {done.Reason}";
            if (shouldAutoCompare)
            {
                _ = InvokeAsync(FetchAndCompareAsync);
            }
        }
        InvokeAsync(StateHasChanged);
    }

    private async Task SelectAsync(string? path)
    {
        StopReplay();
        _path = path;
        _gate = null;
        _gateError = null;
        _stage = null;
        _report = null;
        _reportMsg = null;
        _log = null;
        _confirm = null;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _reviewOpen = false;
        await ResetVirtualPoseAsync();
        if (path is null)
        {
            await OnStageChanged.InvokeAsync(null);
            return;
        }
        var (g, err) = await Api.GetAsync("unite/gate?path=" + Uri.EscapeDataString(path), Ctx.GateStatusDto);
        _gate = g;
        _gateError = err;
        _stage = g?.NextStage ?? g?.StageList?.FirstOrDefault();
        await OnStageChanged.InvokeAsync(_stage);
        ResetCommandForStage();
    }

    private void ResetCommandForStage()
    {
        if (!CommandsAllowed)
        {
            Array.Clear(_cmd);
            return;
        }
        var b = Brain;
        for (var i = 0; i < Axes.Length; i++)
        {
            var range = b?.CommandRanges?.GetValueOrDefault(Axes[i]);
            _cmd[i] = range is { Count: 2 } r
                ? (i == 1 && HasLeftRightVy && r[0] < 0 && r[1] > 0 ? Math.Round(r[1] * 0.5, 2) : Math.Round((r[0] + r[1]) / 2, 2))
                : 0;
        }
    }

    private void Show(BenchResultDto? res, string? err, string okText, bool real)
    {
        _msgReal = real;
        _msgOk = err is null && res is { Ok: true };
        _msg = _msgOk ? okText : (res?.NeedsRobot == true ? "Connect the R1 in Step 1 first. " : string.Empty) + (err ?? res?.Error);
    }

    private async Task RehearseAsync()
    {
        StopReplay();
        _busy = true;
        var (res, err) = await Api.PostAsync("unite/stage/start",
            StageRequest("sim", Observe: false), Ctx.StageStartRequest, Ctx.BenchResultDto);
        Show(res, err, $"Previewing {_stage} in 3D…", false);
        _busy = false;
    }

    private async Task StopVirtualAsync()
    {
        var res = await Api.StopAsync();
        _msgReal = false;
        _msgOk = res.Ok;
        _msg = res.Ok ? "Stopped the virtual preview." : res.Error;
    }

    private async Task StopReadOnlyAsync()
    {
        var res = await Api.StopAsync();
        _msgReal = true;
        _msgOk = res.Ok;
        _msg = res.Ok ? "Stopped the no-power action." : res.Error;
    }

    private async Task PushAsync()
    {
        _busy = true;
        _msgOk = true;
        _msgReal = true;
        _msg = "Copying the brain to the physical R1…";
        StateHasChanged();
        var (res, err) = await Api.PostAsync("unite/gate/push", new BrainStageRequest(_path!, _stage!, ActiveBalancePath), Ctx.BrainStageRequest, Ctx.BenchResultDto);
        Show(res, err, $"Copied with a {_stage} permit ({res?.TicketHours:0.#} h).", true);
        if (_msgOk)
        {
            _copied = ScopeRunKey;
            _observedOk = false;
            _observedAt = null;
            if (_path is not null)
            {
                _gate = (await Api.GetAsync("unite/gate?path=" + Uri.EscapeDataString(_path), Ctx.GateStatusDto)).Value ?? _gate;
            }
        }
        _busy = false;
    }

    private async Task CheckObserveAsync(double? durationOverride = null)
    {
        _busy = true;
        _lastObserve = true;
        var (res, err) = await Api.PostAsync("unite/stage/start",
            StageRequest("real", Observe: true, durationOverride: durationOverride), Ctx.StageStartRequest, Ctx.BenchResultDto);
        Show(res, err, $"Checking {_stage} on the R1 (no motor power)…", true);
        _busy = false;
    }

    private async Task StageAndDryRunAsync()
    {
        if (!Copied)
        {
            await PushAsync();
            if (!_msgOk || !Copied)
            {
                return;
            }
        }
        await CheckObserveAsync(durationOverride: 4.0);
    }

    private void ToggleVirtTab(string tab) => _virtTab = _virtTab == tab ? null : tab;

    private void SetVy(double v)
    {
        _cmd[1] = v;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = null;
    }

    private async Task StartRealAsync()
    {
        StopReplay();
        _busy = true;
        _lastObserve = false;
        var (res, err) = await Api.PostAsync("unite/stage/start",
            StageRequest("real"), Ctx.StageStartRequest, Ctx.BenchResultDto);
        Show(res, err, $"{_stage} is running on the R1. STOP is in Step 1.", true);
        _confirm = null;
        _busy = false;
    }

    private bool IsActiveJoint(JointSpec joint) => _scope switch
    {
        "left-arm" => joint.Group == JointGroup.LeftArm,
        "right-arm" => joint.Group == JointGroup.RightArm,
        "arms" => joint.Group is JointGroup.LeftArm or JointGroup.RightArm,
        _ => true,
    };

    private void SelectStage(string s)
    {
        if (_stage == s)
        {
            return;
        }
        _stage = s;
        ResetCommandForStage();
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = string.Empty;
        _report = null;
        _reportMsg = null;
        _msgReal = false;
        _msgOk = true;
        _msg = $"Stage changed to {StageLabel(s)}. Preview in 3D before deploying to R1.";
        _ = OnStageChanged.InvokeAsync(_stage);
    }

    private void SelectScope(string scope)
    {
        if (_scope == scope)
        {
            return;
        }
        _scope = scope;
        _copied = null;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = null;
        _msgReal = false;
        _msgOk = true;
        _msg = $"Virtual and physical scope changed to {ActiveJointSummary}. Preview again before deployment.";
    }

    private void SelectGainScale(double gs)
    {
        if (Math.Abs(_gainScale - gs) < 0.01)
        {
            return;
        }
        _gainScale = gs;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = null;
        _msgReal = false;
        _msgOk = true;
        _msg = $"Gain scale set to {gs * 100:0}%. Preview in 3D before deploying to R1.";
    }

    private void ToggleBalanceHold(bool on)
    {
        _useBalanceHold = on;
        if (on && string.IsNullOrWhiteSpace(_balanceBrainPath))
        {
            _balanceBrainPath = StandingBalanceOptions.FirstOrDefault()?.Value;
        }
        _copied = null;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = null;
    }

    private void SelectBalanceBrain(string? path)
    {
        if (_balanceBrainPath == path)
        {
            return;
        }
        _balanceBrainPath = path;
        _copied = null;
        _previewedOk = false;
        _observedOk = false;
        _observedAt = null;
        _confirm = null;
    }

    private StageStartRequest StageRequest(string target, bool Observe = false, double? durationOverride = null) =>
        new(_path!, _stage!, target, CommandsAllowed ? [.. _cmd] : [0, 0, 0], target == "real" && !Observe ? _confirm : null, durationOverride ?? _duration, Observe, ActiveJointNames, _gainScale, ActiveBalancePath, ActiveBalancePath is not null ? _balanceHoldS : null);

    private Task ResetVirtualPoseAsync() => _virtualTwin is not null ? _virtualTwin.ResetNeutralAsync() : Task.CompletedTask;

    private async Task EmergencyStopFromStep3Async()
    {
        var (res, err) = await Api.EstopAsync();
        _msgReal = true;
        _msgOk = res?.Ok == true;
        _msg = res?.Ok == true ? "STOP sent to real R1 — motors released." : $"STOP error: {res?.Error ?? err ?? "use remote L2+B"}";
        await Ui.RefreshNowAsync();
    }

    private async Task FetchAsync()
    {
        _busy = true;
        await FetchCoreAsync();
        _busy = false;
    }

    private async Task FetchAndCompareAsync()
    {
        _busy = true;
        if (await FetchCoreAsync() && _log is not null)
        {
            await ReportCoreAsync(null);
            if (_report is { SimRealDiff: { } sd })
            {
                _msgReal = true;
                _msgOk = sd.Ok;
                _msg = $"Compared against virtual preview: largest gap {F(sd.MaxDeg, "0.00")}° ({sd.WorstJoint}) — click Pass or Fail above to record.";
            }
        }
        _busy = false;
    }

    private async Task<bool> FetchCoreAsync()
    {
        _reportOk = true;
        _reportMsg = "Copying the log from the R1…";
        StateHasChanged();
        var (res, err) = await Api.PostAsync("unite/stage/fetch_log", new BrainStageRequest(_path!, _stage!), Ctx.BrainStageRequest, Ctx.BenchResultDto);
        _reportOk = err is null && res is { Ok: true };
        _reportMsg = _reportOk ? $"Copied {Path.GetFileName(res!.RealLog)}." : (res?.NeedsRobot == true ? "Connect the R1 first (Step 1). " : string.Empty) + (err ?? res?.Error);
        _runs = (await Api.GetAsync("unite/runs", Ctx.UniteRunsDto)).Value ?? _runs;
        if (res?.RealLog is { } l)
        {
            _log = _runs?.Logs?.FirstOrDefault(x => x.File.EndsWith(Path.GetFileName(l), StringComparison.Ordinal))?.File ?? _log;
        }
        return _reportOk;
    }

    private async Task ReportAsync(string? outcome)
    {
        _busy = true;
        await ReportCoreAsync(outcome);
        _busy = false;
    }

    private async Task ReportCoreAsync(string? outcome)
    {
        _reportMsg = "Comparing R1 log against virtual preview (up to a minute)…";
        _reportOk = true;
        StateHasChanged();
        var (res, err) = await Api.PostAsync("bringup/report", new BringupReportRequest(_path!, _stage!, _log!, outcome, _note ?? string.Empty), Ctx.BringupReportRequest, Ctx.BringupReportDto);
        _report = res is { Ok: true } ? res : null;
        _reportOk = err is null;
        _reportMsg = err ?? (outcome is null ? "Diagnostics updated." : res?.Outcome is null && outcome == "pass" ? null : res?.Outcome is null ? "Compared, but not recorded." : $"Recorded: {res.Outcome}.");
        _reports = (await Api.GetAsync("bringup/reports", Ctx.BringupReportsDto)).Value ?? _reports;
        if (_path is not null && outcome is not null)
        {
            _gate = (await Api.GetAsync("unite/gate?path=" + Uri.EscapeDataString(_path), Ctx.GateStatusDto)).Value ?? _gate;
        }
    }

    private async Task ReadRealAsync()
    {
        var res = await Api.SnapshotAsync(practice: false);
        _msgReal = true;
        _msgOk = res.Ok;
        _msg = res.Ok ? "Reading the robot (no motor power)…" : res.Error;
        await Ui.RefreshNowAsync();
    }

    private async Task LiveRealAsync()
    {
        var res = await Api.MonitorAsync(practice: false);
        _msgReal = true;
        _msgOk = res.Ok;
        _msg = res.Ok ? "Streaming 20 Hz joint telemetry for 30 s (no motor power)." : res.Error;
        await Ui.RefreshNowAsync();
    }

    private async Task MoveFromPanelAsync(MoveJointRequest req)
    {
        var res = await Api.MoveJointAsync(req);
        _msgReal = req.Target == "real";
        _msgOk = res.Ok;
        _msg = res.Ok ? $"Moving {req.Joint.Replace("_joint", string.Empty).Replace('_', ' ')} to {req.TargetDeg:+0.0;-0.0;0.0}°…" : res.Error;
        await Ui.RefreshNowAsync();
    }

    private void OnReplayScrub(int frame)
    {
        _replayActive = true;
        _replayFrame = frame;
        if (!_ghost)
        {
            _ghost = true;
        }
    }

    private void StopReplay()
    {
        _replayCts?.Cancel();
        _replayCts?.Dispose();
        _replayCts = null;
        _replayPlaying = false;
        _replayActive = false;
        _replayFrame = 0;
    }

    private Task ToggleReplayPlayAsync()
    {
        if (ActiveReplay?.T is not { Count: >= 2 } times)
        {
            return Task.CompletedTask;
        }
        if (_replayPlaying)
        {
            _replayCts?.Cancel();
            _replayPlaying = false;
            return Task.CompletedTask;
        }
        _replayActive = true;
        _ghost = true;
        _replayPlaying = true;
        if (_replayFrame >= times.Count - 1)
        {
            _replayFrame = 0;
        }
        _replayCts?.Cancel();
        _replayCts?.Dispose();
        _replayCts = new CancellationTokenSource();
        var ct = _replayCts.Token;
        var frameMs = Math.Clamp((int)Math.Round((times[^1] - times[0]) * 1000.0 / Math.Max(1, times.Count - 1)), 50, 200);
        _ = RunReplayLoopAsync(times.Count, frameMs, ct);
        return Task.CompletedTask;
    }

    private async Task RunReplayLoopAsync(int totalFrames, int frameMs, CancellationToken ct)
    {
        try
        {
            while (!ct.IsCancellationRequested)
            {
                await Task.Delay(frameMs, ct);
                _replayFrame = (_replayFrame + 1) % totalFrames;
                await InvokeAsync(StateHasChanged);
            }
        }
        catch (OperationCanceledException)
        {
            // paused or exited
        }
    }

    public void Dispose()
    {
        Ui.Changed -= OnChanged;
        StopReplay();
        GC.SuppressFinalize(this);
    }
}

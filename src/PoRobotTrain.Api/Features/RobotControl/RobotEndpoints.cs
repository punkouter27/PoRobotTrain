using System.Text.Json;
using System.Text.Json.Serialization.Metadata;
using FluentValidation;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;

namespace PoRobotTrain.Api.Features.RobotControl;

public static class RobotEndpoints
{
    public static IEndpointRouteBuilder MapRobotEndpoints(this IEndpointRouteBuilder app)
    {
        var group = app.MapGroup("/api/robot").WithTags("RobotControl");

        group.MapGet("/status", async (string? skills, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteAsync(() => client.GetStatusAsync(skills, ct)));

        group.MapPost("/preview", async (PreviewRequest req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.PreviewAsync(req, ct)));

        group.MapPost("/check", async (BehaviourParamsDto req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.CheckAsync(req, ct)));

        group.MapPost("/monitor", async (ActionModeRequest? req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.MonitorAsync(req, ct)));

        group.MapPost("/snapshot", async (ActionModeRequest? req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.SnapshotAsync(req, ct)));

        group.MapPost("/move-joint", async (MoveJointRequest req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.MoveJointAsync(req, ct)));

        group.MapPost("/run", async (RunRequest req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.RunAsync(req, ct)));

        group.MapPost("/stop", async (IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.StopAsync(ct)));

        // Voice intent (suggest-only), robustness explorer and the simulation-only walk sandbox (docs/service_api.md)
        group.MapPost("/assistant/interpret", async (AssistantInterpretRequest req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteAsync(() => client.InterpretAsync(req, ct)));

        group.MapGet("/robustness", async (IRobotControlClient client, CancellationToken ct) =>
            await ExecuteAsync(() => client.GetRobustnessAsync(ct)));

        group.MapPost("/robustness/run", async (RobustnessRunRequest? req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.RunRobustnessAsync(req ?? new RobustnessRunRequest(), ct)));

        group.MapGet("/walk/state", async (IRobotControlClient client, CancellationToken ct) =>
            await ExecuteAsync(() => client.GetWalkStateAsync(ct)));

        // docs/prd.md E2, gate 3: the owner's verdict on a session. Checked with the page's validators, then forwarded;
        // the service checks the gate order again (a brain is verified only after its virtual and real-robot gates).
        group.MapPost("/skills/verify", (VerifySkillRequest req, IValidator<VerifySkillRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req) is { } bad ? Task.FromResult(bad) : ForwardJsonAsync("skills/verify", req, RobotJsonContext.Default.VerifySkillRequest, client, ct));

        group.MapPost("/skills/reject", (RejectSkillRequest req, IValidator<RejectSkillRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req) is { } bad ? Task.FromResult(bad) : ForwardJsonAsync("skills/reject", req, RobotJsonContext.Default.RejectSkillRequest, client, ct));

        group.MapPost("/walk/start", async (WalkStartRequest? req, IValidator<WalkStartRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req ?? new WalkStartRequest())
            ?? await ExecuteCommandAsync(() => client.WalkStartAsync(req ?? new WalkStartRequest(), ct)));

        group.MapPost("/walk/command", async (WalkCommandRequest req, IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.WalkCommandAsync(req, ct)));

        group.MapPost("/walk/reset", async (IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.WalkResetAsync(ct)));

        group.MapPost("/walk/stop", async (IRobotControlClient client, CancellationToken ct) =>
            await ExecuteCommandAsync(() => client.WalkStopAsync(ct)));

        // simulation features (docs/sim_features.md): props, replay, action filter, scenario scripts. Checked here with
        // the same validators the page uses, then forwarded; the service checks again.
        group.MapPost("/walk/throw", async (WalkThrowRequest req, IValidator<WalkThrowRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req) ?? await ExecuteCommandAsync(() => client.WalkThrowAsync(req, ct)));

        group.MapPost("/walk/replay", async (WalkReplayRequest req, IValidator<WalkReplayRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req) ?? await ExecuteCommandAsync(() => client.WalkReplayAsync(req, ct)));

        group.MapPost("/walk/filter", async (WalkFilterRequest req, IValidator<WalkFilterRequest> validator, IRobotControlClient client, CancellationToken ct) =>
            Refuse(validator, req) ?? await ExecuteCommandAsync(() => client.WalkFilterAsync(req, ct)));

        group.MapPost("/walk/scenario", async (WalkScenarioRequest req, IRobotControlClient client, CancellationToken ct) =>
            req.Stop != true && string.IsNullOrWhiteSpace(req.Id)
                ? Results.BadRequest(new CommandResultDto(false, "Pick a scenario."))
                : await ExecuteCommandAsync(() => client.WalkScenarioAsync(req, ct)));

        MapConsole(group);

        group.MapGet("/view.png", async (string? mode, string? cam, int? j, double? deg, IRobotControlClient client, CancellationToken ct) =>
        {
            try
            {
                var bytes = await client.GetViewPngAsync(mode, cam, j, deg, ct);
                return Results.File(bytes, "image/png");
            }
            catch (Exception ex) when (IsServiceFailure(ex))
            {
                return ToProblem(ex);
            }
        });

        // Upgrade #8: SSE telemetry proxy (/api/robot/stream/telemetry -> Python service /stream/telemetry)
        group.MapGet("/stream/telemetry", async (
            string? channel,
            int? hz,
            HttpContext ctx,
            IHttpClientFactory httpFactory,
            Microsoft.Extensions.Options.IOptions<RobotServiceOptions> opts,
            CancellationToken ct) =>
        {
            var ch = Uri.EscapeDataString(string.IsNullOrWhiteSpace(channel) ? "walk" : channel);
            var rate = Math.Clamp(hz ?? 20, 1, 30);
            var client = httpFactory.CreateClient();
            client.BaseAddress = new Uri(opts.Value.BaseUrl);
            client.Timeout = Timeout.InfiniteTimeSpan;
            try
            {
                using var resp = await client.GetAsync(
                    $"/stream/telemetry?channel={ch}&hz={rate}",
                    HttpCompletionOption.ResponseHeadersRead,
                    ct);
                if (!resp.IsSuccessStatusCode)
                {
                    ctx.Response.StatusCode = (int)resp.StatusCode;
                    return;
                }
                ctx.Response.ContentType = "text/event-stream";
                ctx.Response.Headers.CacheControl = "no-cache";
                await using var stream = await resp.Content.ReadAsStreamAsync(ct);
                var buf = new byte[4096];
                int n;
                while ((n = await stream.ReadAsync(buf, ct)) > 0)
                {
                    await ctx.Response.Body.WriteAsync(buf.AsMemory(0, n), ct);
                    await ctx.Response.Body.FlushAsync(ct);
                }
            }
            catch (OperationCanceledException)
            {
                // Client disconnected
            }
            catch (HttpRequestException)
            {
                if (!ctx.Response.HasStarted)
                {
                    ctx.Response.StatusCode = StatusCodes.Status503ServiceUnavailable;
                }
            }
        });

        return app;
    }

    // Operator console (docs/service_api.md sections 4-7). Each route is forwarded to the same path on the behaviour
    // service; {name} is re-encoded from the route value so only a single path segment reaches the service.
    internal static readonly string[] ConsoleGets =
    [
        "health", "versions", "events", "history/temps", "power", "imu", "camera.png", "limits", "poses", "motions",
        "motions/record", "motions/{name}", "motions/{name}/export", "player", "calibration/offsets", "network",
        "preflight", "docs", "docs/{name}", "assistant/chat/history", "diagnostics",
        "skills", "skills/detail",
        // simulation features (docs/sim_features.md): scenario list, logged runs, training montage, MCAP export
        "scenarios", "runs", "runs/export.mcap", "skills/montage",
    ];

    internal static readonly string[] ConsolePosts =
    [
        "estop", "limits", "limits/reset", "mode", "poses/preview", "motions/check", "motions/save", "motions/delete",
        "motions/import", "motions/play", "motions/record/start", "motions/record/stop", "player/stop",
        "calibration/capture", "calibration/save", "network/test", "network/profiles", "network/profiles/delete",
        "network/active", "preflight", "preflight/reset", "assistant/chat", "assistant/chat/reset", "diagnostics/run",
        "skills/train", "skills/activate", "skills/push", "skills/share",
        // simulation features (docs/sim_features.md): policy duel, sim-to-real gap check, taught head poses
        "skills/duel", "gap", "poses", "poses/delete",
    ];

    private static void MapConsole(RouteGroupBuilder group)
    {
        foreach (var route in ConsoleGets)
        {
            group.MapGet("/" + route, (HttpContext ctx, IRobotControlClient client, CancellationToken ct) =>
                ForwardAsync(ctx, route, HttpMethod.Get, client, ct)).WithTags("RobotConsole");
        }
        foreach (var route in ConsolePosts)
        {
            group.MapPost("/" + route, (HttpContext ctx, IRobotControlClient client, CancellationToken ct) =>
                ForwardAsync(ctx, route, HttpMethod.Post, client, ct)).WithTags("RobotConsole");
        }
    }

    private static async Task<IResult> ForwardAsync(HttpContext ctx, string route, HttpMethod method, IRobotControlClient client, CancellationToken ct)
    {
        var path = "/" + route;
        if (route.Contains("{name}", StringComparison.Ordinal))
        {
            var name = ctx.Request.RouteValues["name"]?.ToString() ?? string.Empty;
            path = path.Replace("{name}", Uri.EscapeDataString(name), StringComparison.Ordinal);
        }
        const int maxForwardBytes = 2 * 1024 * 1024;
        byte[]? body = null;
        if (method != HttpMethod.Get)
        {
            using var ms = new MemoryStream();
            var buf = new byte[16 * 1024];
            int read;
            while ((read = await ctx.Request.Body.ReadAsync(buf, ct)) > 0)
            {
                if (ms.Length + read > maxForwardBytes)
                {
                    return Results.StatusCode(StatusCodes.Status413PayloadTooLarge);
                }
                ms.Write(buf, 0, read);
            }
            body = ms.ToArray();
        }
        return await SendAsync(method, path + ctx.Request.QueryString.Value, body, client, ct);
    }

    /// <summary>A request already checked with its validator, forwarded to the same path on the behaviour service.</summary>
    private static Task<IResult> ForwardJsonAsync<T>(string route, T request, JsonTypeInfo<T> type, IRobotControlClient client, CancellationToken ct) =>
        SendAsync(HttpMethod.Post, "/" + route, JsonSerializer.SerializeToUtf8Bytes(request, type), client, ct);

    private static async Task<IResult> SendAsync(HttpMethod method, string pathAndQuery, byte[]? body, IRobotControlClient client, CancellationToken ct)
    {
        try
        {
            var res = await client.ForwardAsync(method, pathAndQuery, body, ct);
            if (res.StatusCode == StatusCodes.Status404NotFound && IsOldServiceNotFound(res.Body))
            {
                return Unavailable(new HttpRequestException("not found", null, System.Net.HttpStatusCode.NotFound));
            }
            return new ForwardedResult(res);
        }
        catch (Exception ex) when (IsServiceFailure(ex))
        {
            return ToProblem(ex);
        }
    }

    /// <summary>Writes the service's status code, content type and body unchanged.</summary>
    private sealed class ForwardedResult(ForwardResult res) : IResult
    {
        public async Task ExecuteAsync(HttpContext httpContext)
        {
            httpContext.Response.StatusCode = res.StatusCode;
            httpContext.Response.ContentType = res.ContentType;
            httpContext.Response.Headers.CacheControl = "no-store";
            httpContext.Response.ContentLength = res.Body.Length;
            await httpContext.Response.Body.WriteAsync(res.Body);
        }
    }

    // An older service answers an unknown path with exactly {"ok": false, "error": "not found"}.
    private static bool IsOldServiceNotFound(byte[] body)
    {
        try
        {
            using var doc = System.Text.Json.JsonDocument.Parse(body);
            return doc.RootElement.TryGetProperty("error", out var e) && e.ValueKind == System.Text.Json.JsonValueKind.String
                && e.GetString() == "not found";
        }
        catch (System.Text.Json.JsonException)
        {
            return false;
        }
    }

    /// <summary>400 with the first rule broken (same shape as a service refusal), or null when the request is valid.</summary>
    private static IResult? Refuse<T>(IValidator<T> validator, T request)
    {
        var result = validator.Validate(request);
        return result.IsValid ? null : Results.BadRequest(new CommandResultDto(false, result.Errors[0].ErrorMessage));
    }

    private static async Task<IResult> ExecuteAsync<T>(Func<Task<T>> action)
    {
        try
        {
            return Results.Ok(await action());
        }
        catch (Exception ex) when (IsServiceFailure(ex))
        {
            return ToProblem(ex);
        }
    }

    private static async Task<IResult> ExecuteCommandAsync(Func<Task<CommandResultDto>> action)
    {
        try
        {
            var res = await action();
            return res.Ok ? Results.Ok(res) : Results.BadRequest(res);
        }
        catch (Exception ex) when (IsServiceFailure(ex))
        {
            return ToProblem(ex);
        }
    }

    // The service could not be reached (HttpRequestException) or RobotServiceTimeoutHandler gave up on it (a
    // TaskCanceledException wrapping TimeoutException). A browser abort (plain cancellation) is not a service failure.
    private static bool IsServiceFailure(Exception ex) =>
        ex is HttpRequestException || ex is TaskCanceledException { InnerException: TimeoutException };

    /// <summary>The one mapping from a failed service call to a problem response: 504 slow, 501 old service, else 503.</summary>
    private static IResult ToProblem(Exception ex) => ex switch
    {
        TaskCanceledException => Results.Problem(title: "RobotControl service timed out", statusCode: StatusCodes.Status504GatewayTimeout),
        HttpRequestException http => Unavailable(http),
        _ => throw new ArgumentException("not a service failure", nameof(ex)),
    };

    // The socket-level cause (refused, reset, ...), not HttpClient's generic "An error occurred while sending the request".
    private static Exception Innermost(Exception ex) => ex.InnerException is { } inner ? Innermost(inner) : ex;

    // A 404 from the service means it is running but predates the endpoint (restart it from the current RobotControl).
    private static IResult Unavailable(HttpRequestException ex) => ex.StatusCode == System.Net.HttpStatusCode.NotFound
        ? Results.Problem(
            title: "RobotControl service has no such endpoint",
            detail: "robotcontrol.behaviours.service is running but does not provide this endpoint; restart it from the current RobotControl.",
            statusCode: StatusCodes.Status501NotImplemented)
        : Results.Problem(
            title: "RobotControl service unavailable",
            detail: $"Could not reach robotcontrol.behaviours.service: {Innermost(ex).Message}",
            statusCode: StatusCodes.Status503ServiceUnavailable);
}

namespace PoRobotTrain.Api.Features.RobotControl;

/// <summary>
/// Per-request timeout for calls to the behaviour service. Most endpoints answer at once (5 s, as before); the skill
/// tools of docs/sim_features.md run headless MuJoCo or read logs first (policy duel, gap check, training montage), so
/// they get longer. The HttpClient's own timeout is the ceiling (Program.cs).
/// </summary>
public sealed class RobotServiceTimeoutHandler : DelegatingHandler
{
    public static readonly TimeSpan Default = TimeSpan.FromSeconds(5);

    /// <summary>The ceiling set on the HttpClient; stays under the browser HttpClient's 100 s default.</summary>
    public static readonly TimeSpan Ceiling = TimeSpan.FromSeconds(95);

    private static readonly Dictionary<string, TimeSpan> Slow = new(StringComparer.Ordinal)
    {
        ["/skills/duel"] = TimeSpan.FromSeconds(90),
        ["/gap"] = TimeSpan.FromSeconds(60),
        ["/skills/montage"] = TimeSpan.FromSeconds(60),
    };

    // Reads the body here, so a socket dropped mid-body is caught (and retried) inside this handler.
    private async Task<HttpResponseMessage> SendBufferedAsync(HttpRequestMessage request, CancellationToken ct)
    {
        var resp = await base.SendAsync(request, ct);
        try
        {
            await resp.Content.LoadIntoBufferAsync(ct);
            return resp;
        }
        catch
        {
            resp.Dispose();
            throw;
        }
    }

    // Aborted/reset socket, or the service closed it before answering (no bytes at all): the request never ran there.
    private static bool IsDroppedSocket(Exception ex) =>
        ex is System.Net.Sockets.SocketException { SocketErrorCode: System.Net.Sockets.SocketError.ConnectionAborted or System.Net.Sockets.SocketError.ConnectionReset }
        || ex is HttpRequestException { HttpRequestError: HttpRequestError.ResponseEnded }
        || (ex.InnerException is { } inner && IsDroppedSocket(inner));

    public static TimeSpan TimeoutFor(string? path) =>
        path is not null && Slow.TryGetValue(path, out var t) ? t : Default;

    protected override async Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken)
    {
        using var cts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        cts.CancelAfter(TimeoutFor(request.RequestUri?.AbsolutePath));
        try
        {
            if (request.Method != HttpMethod.Get)
            {
                return await base.SendAsync(request, cts.Token);
            }
            // A GET (read-only, never moves anything) whose loopback socket was aborted or reset is retried up to twice,
            // inside the same deadline. Seen on Windows under ~24 parallel polls (E2EUI 2026-12-01: WSAECONNABORTED,
            // about 1 in 500 proxied GETs, in short bursts; direct calls to the service never showed it).
            for (var attempt = 1; ; attempt++)
            {
                try
                {
                    return await SendBufferedAsync(request, cts.Token);
                }
                catch (HttpRequestException ex) when (attempt < 3 && IsDroppedSocket(ex))
                {
                    await Task.Delay(50 * attempt, cts.Token);
                }
            }
        }
        catch (OperationCanceledException ex) when (!cancellationToken.IsCancellationRequested)
        {
            throw new TaskCanceledException($"behaviour service did not answer {request.RequestUri?.AbsolutePath} in time", new TimeoutException(ex.Message, ex));
        }
    }
}

using System.Net;
using System.Text;
using System.Text.Json;
using PoRobotTrain.Api.Features.RobotControl;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>Job-progress payloads and Content-Length framing through the source-generated context.</summary>
public sealed class SandboxContractTests
{
    [Fact]
    public void StatusCarriesJobProgressAndCommandResultCarriesPolicyReason()
    {
        const string json = """
        {"job": "push", "last_result": "", "previewed": null, "checked": null, "check_age_s": null, "can_run_robot": false,
         "why_not_run": null, "mirror_samples": 0, "results": {}, "head": {}, "telemetry": {}, "behaviours": [], "joint_names": [],
         "joint_limits_deg": [], "joint_defaults_deg": [], "lines": [], "progress": {"job": "push", "done": 12, "total": 55}}
        """;
        var s = JsonSerializer.Deserialize(json, RobotJsonContext.Default.RobotStatusDto);
        Assert.Equal(12, s!.Progress!.Done);
        Assert.Equal(55, s.Progress.Total);

        var refused = JsonSerializer.Deserialize("""{"ok": false, "error": "no policy", "policy_reason": "no validated brain"}""",
            RobotJsonContext.Default.CommandResultDto);
        Assert.False(refused!.Ok);
        Assert.Equal("no validated brain", refused.PolicyReason);
    }

    private sealed class RecordingHandler : HttpMessageHandler
    {
        public List<(string Path, long? Length, bool Chunked, string Body)> Requests { get; } = [];

        protected override async Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct)
        {
            // read the length BEFORE the body: reading buffers the content, after which any content reports a length
            var length = request.Content?.Headers.ContentLength;
            var body = request.Content is null ? string.Empty : await request.Content.ReadAsStringAsync(ct);
            Requests.Add((request.RequestUri!.AbsolutePath, length, request.Headers.TransferEncodingChunked == true, body));
            return new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent("""{"ok": true}""", Encoding.UTF8, "application/json") };
        }
    }

    // The Python service reads exactly Content-Length bytes (BaseHTTPRequestHandler) and does not decode chunked bodies.
    // Every POST must carry a Content-Length that matches its JSON body.
    [Fact]
    public async Task EveryServicePostCarriesContentLengthAndTheFullBody()
    {
        var handler = new RecordingHandler();
        var client = new RobotControlHttpClient(new HttpClient(handler) { BaseAddress = new Uri("http://127.0.0.1:8765") });

        await client.RunAsync(new RunRequest("neck_turn", 20.0, 0.2, 20.0, Confirm: true));
        await client.PreviewAsync(new PreviewRequest("hand_wave", 20.0, 0.2, 20.0, "sim"));
        await client.MoveJointAsync(new MoveJointRequest("head_yaw_joint", 12.5, "sim"));
        await client.CheckAsync(new BehaviourParamsDto("neck_nod", 10.0, 0.2, 20.0));

        Assert.Equal(4, handler.Requests.Count);
        foreach (var (path, length, chunked, body) in handler.Requests)
        {
            Assert.False(chunked, $"{path} was sent chunked");
            Assert.Equal(Encoding.UTF8.GetByteCount(body), length);
        }
        Assert.Contains("\"confirm\":true", handler.Requests[0].Body, StringComparison.Ordinal);
        Assert.Contains("\"amplitude\":20", handler.Requests[0].Body, StringComparison.Ordinal);
        Assert.Contains("\"target\":\"sim\"", handler.Requests[1].Body, StringComparison.Ordinal);
        Assert.Contains("\"target_deg\":12.5", handler.Requests[2].Body, StringComparison.Ordinal);
        Assert.Contains("\"behaviour\":\"neck_nod\"", handler.Requests[3].Body, StringComparison.Ordinal);
    }
}

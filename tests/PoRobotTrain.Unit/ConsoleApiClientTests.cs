using System.Net;
using System.Text;
using PoRobotTrain.Client.Services;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>Review 2026-11-30: a failed GET must not hand the page a half-filled DTO (null lists crashed Health).</summary>
public sealed class ConsoleApiClientTests
{
    private sealed class FixedHandler(HttpStatusCode code, string body) : HttpMessageHandler
    {
        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct) =>
            Task.FromResult(new HttpResponseMessage(code) { Content = new StringContent(body, Encoding.UTF8, "application/json") });
    }

    private static ConsoleApiClient Client(HttpStatusCode code, string body) =>
        new(new HttpClient(new FixedHandler(code, body)) { BaseAddress = new Uri("http://127.0.0.1:5080") });

    [Fact]
    public async Task FailedGetReturnsNoValueOnlyTheError()
    {
        var (value, error) = await Client(HttpStatusCode.ServiceUnavailable, """{"ok": false, "error": "service restarting"}""")
            .GetAsync("events?level=info", RobotJsonContext.Default.EventsDto);
        Assert.Null(value);
        Assert.Equal("service restarting", error);
    }

    [Fact]
    public async Task FailedPostStillReturnsTheRefusalBody()
    {
        var (value, error) = await Client(HttpStatusCode.BadRequest, """{"ok": false, "error": "refused: pre-flight"}""")
            .PostAsync("estop", new EmptyBody(), RobotJsonContext.Default.EmptyBody, RobotJsonContext.Default.EstopResultDto);
        Assert.NotNull(value);
        Assert.False(value.Ok);
        Assert.Equal("refused: pre-flight", error);
    }
}

using System.Net;
using PoRobotTrain.Api.Features.RobotControl;
using Xunit;

namespace PoRobotTrain.Integration;

/// <summary>RobotServiceTimeoutHandler over a scripted socket layer: a dropped loopback socket on a read-only GET is
/// retried (E2EUI 2026-12-01, WSAECONNABORTED / ResponseEnded under parallel polls); a POST is never sent twice.</summary>
public sealed class ServiceRetryTests
{
    private sealed class DroppingHandler(int drops) : HttpMessageHandler
    {
        public int Calls { get; private set; }

        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct)
        {
            Calls++;
            if (Calls <= drops)
            {
                throw new HttpRequestException(HttpRequestError.ResponseEnded, "The response ended prematurely.");
            }
            return Task.FromResult(new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent("""{"ok":true}""") });
        }
    }

    [Fact]
    public async Task DroppedGetIsRetriedUpToTwiceAndAPostNever()
    {
        var get = new DroppingHandler(drops: 2);
        using (var client = new HttpClient(new RobotServiceTimeoutHandler { InnerHandler = get }) { BaseAddress = new Uri("http://svc") })
        {
            var res = await client.GetAsync("/status");
            Assert.Equal(HttpStatusCode.OK, res.StatusCode);
            Assert.Equal(3, get.Calls);
        }

        var stuck = new DroppingHandler(drops: 3);
        using (var client = new HttpClient(new RobotServiceTimeoutHandler { InnerHandler = stuck }) { BaseAddress = new Uri("http://svc") })
        {
            await Assert.ThrowsAsync<HttpRequestException>(() => client.GetAsync("/status"));
            Assert.Equal(3, stuck.Calls);
        }

        var post = new DroppingHandler(drops: 1);
        using (var client = new HttpClient(new RobotServiceTimeoutHandler { InnerHandler = post }) { BaseAddress = new Uri("http://svc") })
        {
            await Assert.ThrowsAsync<HttpRequestException>(() => client.PostAsync("/run", new StringContent("{}")));
            Assert.Equal(1, post.Calls);
        }
    }
}

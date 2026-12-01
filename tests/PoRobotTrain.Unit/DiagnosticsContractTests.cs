using System.Text.Json;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>docs/prd.md C1, C2: saved diagnostics runs as RobotControl/behaviours/diagnostics.py writes them.</summary>
public sealed class DiagnosticsContractTests
{
    [Fact]
    public void HistoryDeserializesTheServicePayload()
    {
        const string json = """
        {"ok": true, "today": null, "runs": [
          {"at": 1800000000.0, "local_date": "2027-01-15", "stamp": "20270115_090000", "overall": "fail", "passed": false,
           "rows": [{"id": "fresh", "label": "Fresh joint readings", "status": "fail", "detail": "no readings yet: press Read pose"},
                    {"id": "battery", "label": "Battery", "status": "warn", "detail": "no bus voltage reading yet"}]}]}
        """;
        var h = JsonSerializer.Deserialize(json, RobotJsonContext.Default.DiagnosticsHistoryDto)!;
        Assert.Null(h.Today);
        var run = Assert.Single(h.Runs);
        Assert.False(run.Passed);
        Assert.Equal(["fail", "warn"], run.Rows.Select(r => r.Status));
        Assert.Equal("20270115_090000", run.Stamp);
    }
}

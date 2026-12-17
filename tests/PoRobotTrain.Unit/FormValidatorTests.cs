using System.Text.Json;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;
using Xunit;

namespace PoRobotTrain.Unit;

public sealed class FormValidatorTests
{
    private static readonly JsonSerializerOptions WebJson = new(JsonSerializerDefaults.Web);

    [Fact]
    public void VerifyAndRejectSkillValidatorsFollowServiceRules()
    {
        var verify = new VerifySkillRequestValidator();
        Assert.True(verify.Validate(new VerifySkillRequest("look_at", 1, "watched on stand")).IsValid);
        Assert.False(verify.Validate(new VerifySkillRequest("", 1)).IsValid);
        Assert.False(verify.Validate(new VerifySkillRequest("look_at", 0)).IsValid);
        Assert.False(verify.Validate(new VerifySkillRequest("look_at", 1, new string('x', 301))).IsValid);

        var reject = new RejectSkillRequestValidator();
        Assert.True(reject.Validate(new RejectSkillRequest("look_at", 1, "jitters on pitch")).IsValid);
        Assert.False(reject.Validate(new RejectSkillRequest("look_at", 1, "  ")).IsValid);
        Assert.False(reject.Validate(new RejectSkillRequest("look_at", 1, "ab")).IsValid);
        Assert.False(reject.Validate(new RejectSkillRequest("look_at", 1, new string('x', 301))).IsValid);
    }

    [Fact]
    public void DiagSnapshotWrittenByTheApiReadsBackInTheClient()
    {
        // the API serialises with ASP.NET web defaults (camelCase); the client reads with RobotJsonContext
        var dto = new DiagSnapshotDto("PoRobotTrain", "261122", "Production", "http://127.0.0.1:8765", true, "snapshot", 26);
        var json = JsonSerializer.Serialize(dto, WebJson);
        Assert.Equal(dto, JsonSerializer.Deserialize(json, RobotJsonContext.Default.DiagSnapshotDto));
    }
}

using System.Text.Json;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>docs/prd.md "Two kinds of behaviour": the service labels each skill and session stand / world / legacy.</summary>
public sealed class BehaviourKindContractTests
{
    [Fact]
    public void SkillCarriesKindAndPortableForTheActiveBrainAndEachSession()
    {
        const string json = """
        {"id": "hold_centre", "label": "Hold Centre", "desc": "d", "powered": ["head_pitch", "head_yaw"], "max_deg": 30,
         "state": "ready", "reason": "", "interface": "unite", "kind": "stand", "portable": false,
         "versions": [{"version": 6, "active": false, "passed": true, "kind": "world", "portable": true},
                      {"version": 1, "active": false, "passed": true, "kind": "legacy", "portable": false}]}
        """;
        var s = JsonSerializer.Deserialize(json, RobotJsonContext.Default.SkillInfoDto);
        Assert.NotNull(s);
        Assert.Equal("stand", s.Kind);
        Assert.False(s.Portable);
        Assert.Equal(["world", "legacy"], s.Versions!.Select(v => v.Kind));
        Assert.True(s.Versions![0].Portable);
    }

    [Fact]
    public void OlderServicesWithoutKindStillDeserialize()
    {
        var s = JsonSerializer.Deserialize(
            """{"id": "x", "label": "X", "desc": "", "powered": [], "max_deg": 0, "state": "untrained", "reason": ""}""",
            RobotJsonContext.Default.SkillInfoDto);
        Assert.Null(s!.Kind);
        Assert.False(s.Portable);
    }

    [Fact]
    public void SessionCarriesItsPromotionGates()
    {
        const string json = """
        {"version": 5, "active": true, "passed": true, "stage": "physical_passed",
         "physical": {"passed": true, "at": "2026-11-30T19:00:00", "samples": 100, "mean_err_deg": 0.8, "max_err_deg": 2.1,
                      "tol_deg": 3.0, "reason": ""},
         "verified": null, "rejected": {"at": "2026-11-29T10:00:00", "note": "jitter"}}
        """;
        var v = JsonSerializer.Deserialize(json, RobotJsonContext.Default.SkillVersionDto)!;
        Assert.Equal("physical_passed", v.Stage);
        Assert.Equal(0.8, v.Physical!.MeanErrDeg);
        Assert.Null(v.Verified);
        Assert.Equal("jitter", v.Rejected!.Note);
    }

    [Fact]
    public void RejectNeedsAReason()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (string note, bool valid)[] cases =
        [
            ("", false),
            ("ok", false),
            ("   ab  ", false),
            ("head jitters", true),
        ];
        foreach (var (note, valid) in cases)
        {
            try
            {
                Assert.Equal(valid, new PoRobotTrain.Shared.Validation.RejectSkillRequestValidator().Validate(new RejectSkillRequest("hold_centre", 5, note)).IsValid);
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({note}, {valid}): {e.Message}");
            }
        }
    }

    [Fact]
    public void VerifyNoteIsOptionalButBounded()
    {
        var validator = new PoRobotTrain.Shared.Validation.VerifySkillRequestValidator();
        Assert.True(validator.Validate(new VerifySkillRequest("hold_centre", 5)).IsValid);
        Assert.False(validator.Validate(new VerifySkillRequest("hold_centre", 5, new string('x', 301))).IsValid);
        Assert.False(validator.Validate(new VerifySkillRequest("", 5)).IsValid);
    }
}

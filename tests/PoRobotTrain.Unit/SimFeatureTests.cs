using System.Text.Json;
using PoRobotTrain.Api.Features.RobotControl;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>Gap check and taught poses (docs/sim_features.md): form rules, payloads through the source-generated context, helpers.</summary>
public sealed class SimFeatureTests
{
    // ------------------------------------------------------------------ validators

    [Fact]
    public void TaughtPoseFollowsTheServiceRule()
    {
        // One table-driven case (test-count cap): name 1-32 chars of [A-Za-z0-9 _-], yaw +-30, pitch -15..+20.
        (string Name, double Yaw, double Pitch, bool Valid)[] cases =
        [
            ("Look up", 0, 0, true), ("a", -30, -15, true), ("left_low-2", 30, 20, true),
            ("x2345678901234567890123456789012", 0, 0, true), ("x23456789012345678901234567890123", 0, 0, false),
            ("", 0, 0, false), ("   ", 0, 0, false), ("bad/name", 0, 0, false),
            ("ok", 31, 0, false), ("ok", -31, 0, false), ("ok", 0, 21, false), ("ok", 0, -16, false),
        ];
        var validator = new TaughtPoseRequestValidator();
        foreach (var c in cases)
        {
            Assert.True(c.Valid == validator.Validate(new TaughtPoseRequest(c.Name, c.Yaw, c.Pitch)).IsValid, $"{c}");
        }
    }

    [Fact]
    public void GapNeedsTwoDifferentLogFileNames()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (string a, string b, double tol, bool valid)[] cases =
        [
            ("a.csv", "b.csv", 5, true),
            ("a.csv", "a.csv", 5, false),
            ("", "b.csv", 5, false),
            ("../a.csv", "b.csv", 5, false),
            ("a.csv", "b.csv", 0, false),
        ];
        foreach (var (a, b, tol, valid) in cases)
        {
            try
            {
                Assert.Equal(valid, new GapRequestValidator().Validate(new GapRequest(a, b, tol)).IsValid);
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({a}, {b}, {tol}, {valid}): {e.Message}");
            }
        }
    }

    // ------------------------------------------------------------------ payloads

    [Fact]
    public void RequestsUseServiceFieldNamesAndLeaveOutNulls()
    {
        var ctx = RobotJsonContext.Default;
        Assert.Equal("""{"a":"x.csv","b":"y.csv","tol_deg":5}""", JsonSerializer.Serialize(new GapRequest("x.csv", "y.csv"), ctx.GapRequest));
        Assert.Equal("""{"name":"Look up","yaw_deg":0,"pitch_deg":-10}""", JsonSerializer.Serialize(new TaughtPoseRequest("Look up", 0, -10), ctx.TaughtPoseRequest));
    }

    [Fact]
    public void GapCheckRepliesDeserialize()
    {
        var ctx = RobotJsonContext.Default;
        var gap = JsonSerializer.Deserialize("""
            {"ok": true, "joints": ["head_pitch_joint", "head_yaw_joint"], "t": [0.0, 0.02],
             "a_deg": [[0, 0], [1, 2]], "b_deg": [[0, 0], [1.5, 1]], "err_deg": [[0, 0], [0.5, -1]],
             "max_deg": [0.5, 1.0], "rms_deg": [0.35, 0.7], "pass": true}
            """, ctx.GapResultDto)!;
        Assert.True(gap.Pass);
        Assert.Equal(2, gap.ErrDeg!.Count);
        Assert.Equal(-1, gap.ErrDeg[1][1]);

        var runs = JsonSerializer.Deserialize("""{"ok": true, "runs": [{"file": "look_at_sim_20261122_191054.csv", "skill": "look_at", "target": "sim", "stamp": "20261122_191054"}]}""", ctx.RunsDto)!;
        Assert.Equal("sim", runs.Runs![0].Target);
    }

    [Fact]
    public void TaughtPosesKeepTheirIdAndSkipConsolePresets()
    {
        // GET /poses also serves the console's preset poses (name/label/q_deg); only taught ones have id + angles
        const string json = """
        {"ok": true, "poses": [
          {"name": "look_left", "label": "Look left", "say": "", "words": [], "q_deg": {"head_yaw_joint": 30.0}},
          {"id": 3, "name": "Look up", "yaw_deg": 0.0, "pitch_deg": -10.0, "skill": "pose_3"},
          {"id": "a1b2", "name": "Side", "yaw_deg": 20.0, "pitch_deg": 5.0}]}
        """;
        var poses = JsonSerializer.Deserialize(json, RobotJsonContext.Default.TaughtPosesDto)!;
        Assert.Equal(2, poses.Taught.Count);
        Assert.Equal("3", poses.Taught[0].IdText);
        Assert.Equal("pose_3", poses.Taught[0].SkillId);
        Assert.Equal("a1b2", poses.Taught[1].IdText);
        Assert.Equal("pose_a1b2", poses.Taught[1].SkillId);

        // a delete sends the id back exactly as the service gave it (number stays a number)
        var del = JsonSerializer.Serialize(new TaughtPoseDeleteRequest(poses.Taught[0].Id!.Value), RobotJsonContext.Default.TaughtPoseDeleteRequest);
        Assert.Equal("""{"id":3}""", del);
        var delText = JsonSerializer.Serialize(new TaughtPoseDeleteRequest(poses.Taught[1].Id!.Value), RobotJsonContext.Default.TaughtPoseDeleteRequest);
        Assert.Equal("""{"id":"a1b2"}""", delText);
    }

    // ------------------------------------------------------------------ helpers

    [Fact]
    public void PoseFromJointsFillsDefaultsAndIgnoresUnknownNames()
    {
        var q = SimFeatureMath.PoseFromJoints(["head_yaw_joint", "no_such_joint", "head_pitch_joint"], [12.0, 99.0, double.NaN]);
        Assert.Equal(26, q.Length);
        var yaw = RobotJointCatalog.All.Single(j => j.Name == "head_yaw_joint").PolicyIndex;
        var pitch = RobotJointCatalog.All.Single(j => j.Name == "head_pitch_joint");
        Assert.Equal(12.0, q[yaw]);
        Assert.Equal(pitch.DefaultDeg, q[pitch.PolicyIndex]); // NaN keeps the default
        Assert.Equal(RobotJointCatalog.All[0].DefaultDeg, q[0]);
        Assert.Equal(26, SimFeatureMath.PoseFromJoints(["head_yaw_joint"], null).Length);
    }

    [Fact]
    public void HeadPoseSetsOnlyTheHead()
    {
        var q = SimFeatureMath.HeadPose(20, -5);
        var defaults = RobotJointCatalog.All.Select(j => j.DefaultDeg).ToArray();
        var changed = Enumerable.Range(0, 26).Where(i => q[i] != defaults[i]).Select(i => RobotJointCatalog.All[i].Name).ToList();
        Assert.Equal(["head_pitch_joint", "head_yaw_joint"], changed);
    }

    [Fact]
    public void NearestIndexAndErrorColour()
    {
        Assert.Equal(-1, SimFeatureMath.NearestIndex([], 1));
        Assert.Equal(2, SimFeatureMath.NearestIndex([0.0, 0.5, 1.0, 1.5], 0.9));
        Assert.Equal(3, SimFeatureMath.NearestIndex([0.0, 0.5, 1.0, 1.5], 9));
        Assert.Equal((0x2e, 0x7d, 0x4f, 255), ToInts(SimFeatureMath.ErrorColour(0, 5)));
        Assert.Equal((0xff, 0xbd, 0x42, 255), ToInts(SimFeatureMath.ErrorColour(5, 5)));
        Assert.Equal((0xff, 0x5c, 0x57, 255), ToInts(SimFeatureMath.ErrorColour(-50, 5)));
    }

    [Fact]
    public void GapCheckGetsALongerServiceTimeout()
    {
        Assert.Equal(TimeSpan.FromSeconds(5), RobotServiceTimeoutHandler.TimeoutFor("/status"));
        Assert.Equal(TimeSpan.FromSeconds(60), RobotServiceTimeoutHandler.TimeoutFor("/gap"));
        Assert.True(RobotServiceTimeoutHandler.TimeoutFor("/gap") < RobotServiceTimeoutHandler.Ceiling);
    }

    private static (int, int, int, int) ToInts((byte R, byte G, byte B, byte A) c) => (c.R, c.G, c.B, c.A);
}

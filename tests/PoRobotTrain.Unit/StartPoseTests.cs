using PoRobotTrain.Client.Services;
using PoRobotTrain.Shared.Contracts;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>Owner 2026-12-08: the Run page marks where each joint of the real R1 must be for the run to start. The
/// markers mirror the robot code: a brain moves every joint to its joint-map default; a head skill needs head yaw and
/// pitch within 10 deg of straight ahead and leaves every other joint off.</summary>
public sealed class StartPoseTests
{
    private static double[] AtDefaults() => RobotJointCatalog.All.OrderBy(j => j.PolicyIndex).Select(j => j.DefaultDeg).ToArray();

    private static int Idx(string name) => RobotJointCatalog.All.Single(j => j.Name == name).PolicyIndex;

    [Fact]
    public void MarkersAndGapsFollowTheRunner()
    {
        // the reading of 2026-12-08: head turned forward but tilted down, arms folded, feet hanging
        var now = AtDefaults();
        now[Idx("head_yaw_joint")] = -0.8;
        now[Idx("head_pitch_joint")] = -26.6;
        now[Idx("left_shoulder_yaw_joint")] = -83.2;
        now[Idx("left_ankle_pitch_joint")] = -49.8;
        now[Idx("waist_yaw_joint")] = -14.5;

        var brain = StartPose.Compare("brain", now, null).ToDictionary(r => r.Joint.Name);
        (string joint, PoseGap gap)[] brainCases =
        [
            ("head_yaw_joint", PoseGap.Near),
            ("head_pitch_joint", PoseGap.Off),
            ("left_shoulder_yaw_joint", PoseGap.Far),
            ("left_ankle_pitch_joint", PoseGap.Far),
            ("waist_yaw_joint", PoseGap.Off),
            ("right_knee_joint", PoseGap.Near),
        ];
        foreach (var (joint, gap) in brainCases)
        {
            Assert.True(brain[joint].Gap == gap, $"brain {joint}: {brain[joint].Gap}, expected {gap}");
        }
        Assert.Equal(RobotJointCatalog.All.Single(j => j.Name == "left_ankle_pitch_joint").DefaultDeg,
            brain["left_ankle_pitch_joint"].StartDeg);
        Assert.Equal("2 far, 2 off, 22 near", StartPose.Summary(brain.Values.ToList()));

        // a head skill: only the head counts, and anything past 10 deg will not start
        var head = StartPose.Compare("head", now, null).ToDictionary(r => r.Joint.Name);
        Assert.Equal(PoseGap.Near, head["head_yaw_joint"].Gap);
        Assert.Equal(PoseGap.Far, head["head_pitch_joint"].Gap);
        Assert.Equal(0.0, head["head_pitch_joint"].StartDeg);
        Assert.Equal(PoseGap.NotUsed, head["left_shoulder_yaw_joint"].Gap);
        Assert.Null(head["left_shoulder_yaw_joint"].StartDeg);
        Assert.Equal("1 far, 1 near", StartPose.Summary(head.Values.ToList()));

        // the service's defaults win over the generated catalog; no reading shows as unknown, never a guess
        var defs = AtDefaults().ToList();
        defs[Idx("right_knee_joint")] += 40.0;
        Assert.Equal(PoseGap.Far, StartPose.Compare("brain", now, defs).Single(r => r.Joint.Name == "right_knee_joint").Gap);
        var none = StartPose.Compare("brain", null, null);
        Assert.All(none, r => Assert.Equal(PoseGap.Unknown, r.Gap));
        Assert.Equal("no reading", StartPose.Summary(none));
    }
}

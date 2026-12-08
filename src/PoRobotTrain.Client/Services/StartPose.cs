using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Services;

/// <summary>How far one joint of the real R1 is from where the next run starts.</summary>
public enum PoseGap
{
    /// <summary>No reading of this joint.</summary>
    Unknown,

    /// <summary>The run does not power this joint (a head skill moves only the head).</summary>
    NotUsed,

    /// <summary>Within <see cref="StartPose.NearDeg"/> of the start: what the run expects.</summary>
    Near,

    /// <summary>A brain will swing it there in its 3 s move; worth a look.</summary>
    Off,

    /// <summary>Far from the start: a big swing for a brain; a head skill refuses to start.</summary>
    Far,
}

/// <summary>One joint: its measured angle, where the run starts it, and the gap between them (degrees).</summary>
public sealed record JointStart(JointSpec Joint, double? NowDeg, double? StartDeg, double TolDeg, double? GapDeg, PoseGap Gap);

/// <summary>
/// The real R1's joints against the pose the next run starts from (owner 2026-12-08: "markers where the starting
/// positions should be"). Mirrors what the robot code does, never a guess:
/// <list type="bullet">
/// <item>a brain (<c>unite_runner</c>): every joint is powered and moved to the joint-map default over 3 s
/// (<c>PolicyRunner.ramp_to(hold_full)</c>), so each default is a start marker;</item>
/// <item>a head skill (<c>behaviours.runner</c>): only the head is powered and it refuses to start unless yaw and pitch
/// are within 10 deg of straight ahead (<c>SweepParams.start_tol_deg</c>); the other joints are not used.</item>
/// </list>
/// </summary>
public static class StartPose
{
    public const double NearDeg = 10.0;
    public const double FarDeg = 30.0;

    private static readonly HashSet<string> HeadJoints = new(StringComparer.Ordinal) { "head_yaw_joint", "head_pitch_joint" };

    /// <summary><paramref name="mode"/>: "brain" or "head". <paramref name="nowDeg"/>: the 26 measured angles in policy
    /// order (null = no reading). <paramref name="defaultsDeg"/>: the joint-map defaults from /status (null = the
    /// generated catalog's).</summary>
    public static IReadOnlyList<JointStart> Compare(string mode, IReadOnlyList<double>? nowDeg, IReadOnlyList<double>? defaultsDeg)
    {
        var head = mode == "head";
        var defs = defaultsDeg is { Count: >= 26 } ? defaultsDeg : null;
        var list = new List<JointStart>(RobotJointCatalog.All.Count);
        foreach (var j in RobotJointCatalog.All)
        {
            double? now = nowDeg is { } q && j.PolicyIndex < q.Count ? q[j.PolicyIndex] : null;
            if (head && !HeadJoints.Contains(j.Name))
            {
                list.Add(new JointStart(j, now, null, 0.0, null, PoseGap.NotUsed));
                continue;
            }
            var start = head ? 0.0 : defs?[j.PolicyIndex] ?? j.DefaultDeg;
            double? gap = now is double n ? n - start : null;
            var gapClass = gap is not double g ? PoseGap.Unknown
                : Math.Abs(g) <= NearDeg ? PoseGap.Near
                : head || Math.Abs(g) > FarDeg ? PoseGap.Far
                : PoseGap.Off;
            list.Add(new JointStart(j, now, start, NearDeg, gap, gapClass));
        }
        return list;
    }

    /// <summary>"3 far, 5 off, 16 near" for the joints the run uses.</summary>
    public static string Summary(IReadOnlyList<JointStart> joints)
    {
        var used = joints.Where(j => j.Gap is not PoseGap.NotUsed).ToList();
        if (used.All(j => j.Gap == PoseGap.Unknown))
        {
            return "no reading";
        }
        var parts = new List<string>();
        foreach (var (gap, word) in new[] { (PoseGap.Far, "far"), (PoseGap.Off, "off"), (PoseGap.Near, "near") })
        {
            var n = used.Count(j => j.Gap == gap);
            if (n > 0)
            {
                parts.Add($"{n} {word}");
            }
        }
        return string.Join(", ", parts);
    }
}

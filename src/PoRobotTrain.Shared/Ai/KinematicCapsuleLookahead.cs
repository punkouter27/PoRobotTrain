using System.Numerics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Capsule primitive representing one robot link segment for fast SIMD clearance checks.
/// </summary>
public readonly record struct LinkCapsule(
    int LinkId,
    Vector3 Start,
    Vector3 End,
    Vector3 LinearVelocity,
    float RadiusMeters);

/// <summary>
/// Closest-approach report emitted by <see cref="KinematicCapsuleLookahead"/>.
/// </summary>
public readonly record struct CollisionLookaheadResult(
    int LinkA,
    int LinkB,
    float MinClearanceMeters,
    bool IsWarning,
    bool IsImminentCollision);

/// <summary>
/// Enhancement #8: Kinematic Safety Envelope &amp; Self-Collision Lookahead.
/// Pure C# SIMD CPU target, 14 capsules with non-adjacent pair bitmask, 100 ms forward extrapolation (50 Hz, &lt;0.15 ms).
/// </summary>
public sealed class KinematicCapsuleLookahead
{
    public const int MaxLinks = 14;
    private readonly ushort[] _adjacentMasks = new ushort[MaxLinks];
    private readonly float _warningMarginMeters;

    public KinematicCapsuleLookahead(float warningMarginMeters = 0.035f)
    {
        _warningMarginMeters = MathF.Max(0.005f, warningMarginMeters);
        // Default kinematic adjacency (parent-child links skip self-check).
        for (var i = 0; i < MaxLinks; i++)
        {
            ushort mask = (ushort)(1 << i);
            if (i > 0)
            {
                mask |= (ushort)(1 << (i - 1));
            }

            if (i + 1 < MaxLinks)
            {
                mask |= (ushort)(1 << (i + 1));
            }

            _adjacentMasks[i] = mask;
        }
    }

    public void SetAdjacent(int linkA, int linkB)
    {
        if ((uint)linkA >= MaxLinks || (uint)linkB >= MaxLinks)
        {
            return;
        }

        _adjacentMasks[linkA] |= (ushort)(1 << linkB);
        _adjacentMasks[linkB] |= (ushort)(1 << linkA);
    }

    public CollisionLookaheadResult Evaluate(ReadOnlySpan<LinkCapsule> capsules, float lookaheadSeconds = 0.10f)
    {
        var count = Math.Min(capsules.Length, MaxLinks);
        var dt = Math.Clamp(lookaheadSeconds, 0f, 0.5f);

        var minClearance = float.PositiveInfinity;
        var bestA = -1;
        var bestB = -1;

        for (var i = 0; i < count; i++)
        {
            var a = capsules[i];
            var aStart = a.Start + (a.LinearVelocity * dt);
            var aEnd = a.End + (a.LinearVelocity * dt);
            var adjMask = (uint)a.LinkId < MaxLinks ? _adjacentMasks[a.LinkId] : (ushort)0;

            for (var j = i + 1; j < count; j++)
            {
                var b = capsules[j];
                if ((uint)b.LinkId < MaxLinks && (adjMask & (1 << b.LinkId)) != 0)
                {
                    continue;
                }

                var bStart = b.Start + (b.LinearVelocity * dt);
                var bEnd = b.End + (b.LinearVelocity * dt);
                var dist = SegmentToSegmentDistance(aStart, aEnd, bStart, bEnd);
                var clearance = dist - (a.RadiusMeters + b.RadiusMeters);

                if (clearance < minClearance)
                {
                    minClearance = clearance;
                    bestA = a.LinkId;
                    bestB = b.LinkId;
                }
            }
        }

        if (bestA < 0)
        {
            return new CollisionLookaheadResult(-1, -1, float.PositiveInfinity, false, false);
        }

        return new CollisionLookaheadResult(
            bestA,
            bestB,
            minClearance,
            minClearance < _warningMarginMeters,
            minClearance <= 0f);
    }

    /// <summary>
    /// Exact Euclidean distance between two 3D line segments (Ericson, Real-Time Collision Detection).
    /// </summary>
    public static float SegmentToSegmentDistance(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2)
    {
        const float eps = 1e-6f;
        var d1 = q1 - p1;
        var d2 = q2 - p2;
        var r = p1 - p2;
        var a = Vector3.Dot(d1, d1);
        var e = Vector3.Dot(d2, d2);
        var f = Vector3.Dot(d2, r);

        float s;
        float t;

        if (a <= eps && e <= eps)
        {
            return Vector3.Distance(p1, p2);
        }

        if (a <= eps)
        {
            s = 0f;
            t = Math.Clamp(f / e, 0f, 1f);
        }
        else
        {
            var c = Vector3.Dot(d1, r);
            if (e <= eps)
            {
                t = 0f;
                s = Math.Clamp(-c / a, 0f, 1f);
            }
            else
            {
                var b = Vector3.Dot(d1, d2);
                var denom = (a * e) - (b * b);

                s = denom > eps ? Math.Clamp(((b * f) - (c * e)) / denom, 0f, 1f) : 0f;
                t = ((b * s) + f) / e;

                if (t < 0f)
                {
                    t = 0f;
                    s = Math.Clamp(-c / a, 0f, 1f);
                }
                else if (t > 1f)
                {
                    t = 1f;
                    s = Math.Clamp((b - c) / a, 0f, 1f);
                }
            }
        }

        var c1 = p1 + (d1 * s);
        var c2 = p2 + (d2 * t);
        return Vector3.Distance(c1, c2);
    }
}

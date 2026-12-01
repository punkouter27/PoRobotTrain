using System.Numerics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Obstacle point in robot-local 2D coordinates for <see cref="ContextSteeringSolver"/>.
/// </summary>
public readonly record struct LocalObstacle(Vector2 RelativePosition, float RadiusMeters);

/// <summary>
/// Output heading and planar speed from <see cref="ContextSteeringSolver"/>.
/// </summary>
public readonly record struct ContextSteeringOutput(
    Vector2 DesiredDirection,
    float SuggestedSpeedScale,
    float BestSlotScore);

/// <summary>
/// Enhancement #10: Context Steering (Interest / Danger Rings) — Level 3 Camera-Driven Following.
/// Pure C# CPU target, two <c>stackalloc float[16]</c> rings at 22.5-degree intervals (25 Hz, &lt;0.04 ms).
/// </summary>
public sealed class ContextSteeringSolver
{
    public const int SlotCount = 16;

    private static readonly Vector2[] SlotDirections = BuildDirections();

    private static Vector2[] BuildDirections()
    {
        var dirs = new Vector2[SlotCount];
        for (var i = 0; i < SlotCount; i++)
        {
            var angle = i * (2f * MathF.PI / SlotCount);
            dirs[i] = new Vector2(MathF.Cos(angle), MathF.Sin(angle));
        }

        return dirs;
    }

    public ContextSteeringOutput Solve(
        Vector2 targetRelativePos,
        ReadOnlySpan<LocalObstacle> obstacles,
        float desiredStandOffMeters = 1.2f,
        float safetyRadiusMeters = 0.75f)
    {
        Span<float> interest = stackalloc float[SlotCount];
        Span<float> danger = stackalloc float[SlotCount];

        var distToTarget = targetRelativePos.Length();
        if (distToTarget < 1e-4f)
        {
            return new ContextSteeringOutput(Vector2.Zero, 0f, 0f);
        }

        var targetDir = targetRelativePos / distToTarget;
        var approachSign = distToTarget >= desiredStandOffMeters ? 1f : -0.6f;

        // Populate interest ring (favor moving toward target, slight strafe preference when near stand-off).
        for (var i = 0; i < SlotCount; i++)
        {
            var dot = Vector2.Dot(SlotDirections[i], targetDir) * approachSign;
            interest[i] = MathF.Max(0f, dot);
        }

        // Populate danger ring from local obstacles.
        var safeRange = MathF.Max(0.25f, safetyRadiusMeters);
        for (var o = 0; o < obstacles.Length; o++)
        {
            var obs = obstacles[o];
            var obsDist = obs.RelativePosition.Length();
            var clearance = obsDist - obs.RadiusMeters;
            if (clearance >= safeRange || obsDist < 1e-4f)
            {
                continue;
            }

            var obsDir = obs.RelativePosition / obsDist;
            var severity = 1f - Math.Clamp(clearance / safeRange, 0f, 1f);

            for (var i = 0; i < SlotCount; i++)
            {
                var alignment = MathF.Max(0f, Vector2.Dot(SlotDirections[i], obsDir));
                var d = alignment * severity;
                if (d > danger[i])
                {
                    danger[i] = d;
                }
            }
        }

        // Mask interest by danger and accumulate weighted direction.
        var accum = Vector2.Zero;
        var bestScore = 0f;
        for (var i = 0; i < SlotCount; i++)
        {
            var masked = MathF.Max(0f, interest[i] - (danger[i] * 1.15f));
            if (masked > bestScore)
            {
                bestScore = masked;
            }

            accum += SlotDirections[i] * masked;
        }

        var mag = accum.Length();
        if (mag < 1e-4f)
        {
            return new ContextSteeringOutput(Vector2.Zero, 0f, 0f);
        }

        var speedScale = Math.Clamp(MathF.Abs(distToTarget - desiredStandOffMeters) / 1.5f, 0f, 1f) * Math.Clamp(bestScore, 0f, 1f);
        return new ContextSteeringOutput(accum / mag, speedScale, bestScore);
    }
}

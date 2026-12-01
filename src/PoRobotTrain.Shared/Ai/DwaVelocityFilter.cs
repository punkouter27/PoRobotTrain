using System.Numerics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// 2D planar velocity command for the R1 Level 2/3 walk policy.
/// </summary>
public readonly record struct PlanarVelocityCommand(float Vx, float Vy, float Vyaw);

/// <summary>
/// Kinematic acceleration and speed limits for <see cref="DwaVelocityFilter"/>.
/// </summary>
public readonly record struct DwaLimits(
    float MaxVx = 0.85f,
    float MinVx = -0.35f,
    float MaxVy = 0.35f,
    float MaxVyaw = 1.1f,
    float MaxAccelLinear = 1.2f,
    float MaxAccelYaw = 2.0f,
    float HorizonSeconds = 0.6f);

/// <summary>
/// Enhancement #7: Dynamic Window Approach (DWA) — Local Velocity Command Filter.
/// Pure C# CPU target, 48 fixed trajectory samples over 0.6 s horizon scored against <see cref="SpatialInfluenceMap"/>,
/// 25 Hz (&lt;0.3 ms).
/// </summary>
public sealed class DwaVelocityFilter
{
    private const int LinearSamples = 8;
    private const int AngularSamples = 6;
    private const int RolloutSteps = 6;

    private readonly DwaLimits _limits;

    public DwaVelocityFilter(DwaLimits? limits = null)
    {
        _limits = limits ?? new DwaLimits();
    }

    public PlanarVelocityCommand Filter(
        Vector2 robotPos,
        float robotYawRad,
        in PlanarVelocityCommand currentVel,
        in PlanarVelocityCommand desiredVel,
        SpatialInfluenceMap? influenceMap,
        float dtSeconds = 0.04f)
    {
        var maxDLinear = _limits.MaxAccelLinear * MathF.Max(0.01f, dtSeconds);
        var maxDYaw = _limits.MaxAccelYaw * MathF.Max(0.01f, dtSeconds);

        var vxMin = Math.Clamp(currentVel.Vx - maxDLinear, _limits.MinVx, _limits.MaxVx);
        var vxMax = Math.Clamp(currentVel.Vx + maxDLinear, _limits.MinVx, _limits.MaxVx);
        var vyClamped = Math.Clamp(
            desiredVel.Vy,
            Math.Clamp(currentVel.Vy - maxDLinear, -_limits.MaxVy, _limits.MaxVy),
            Math.Clamp(currentVel.Vy + maxDLinear, -_limits.MaxVy, _limits.MaxVy));
        var yawMin = Math.Clamp(currentVel.Vyaw - maxDYaw, -_limits.MaxVyaw, _limits.MaxVyaw);
        var yawMax = Math.Clamp(currentVel.Vyaw + maxDYaw, -_limits.MaxVyaw, _limits.MaxVyaw);

        var bestCmd = new PlanarVelocityCommand(
            Math.Clamp(desiredVel.Vx, vxMin, vxMax),
            vyClamped,
            Math.Clamp(desiredVel.Vyaw, yawMin, yawMax));
        var bestScore = float.NegativeInfinity;
        var stepDt = _limits.HorizonSeconds / RolloutSteps;

        for (var li = 0; li < LinearSamples; li++)
        {
            var lt = LinearSamples > 1 ? li / (float)(LinearSamples - 1) : 0.5f;
            var candVx = vxMin + (lt * (vxMax - vxMin));

            for (var ai = 0; ai < AngularSamples; ai++)
            {
                var at = AngularSamples > 1 ? ai / (float)(AngularSamples - 1) : 0.5f;
                var candYaw = yawMin + (at * (yawMax - yawMin));

                // Score tracking fidelity to operator/desired velocity.
                var dvx = candVx - desiredVel.Vx;
                var dyaw = candYaw - desiredVel.Vyaw;
                var trackingScore = -((dvx * dvx * 1.6f) + (dyaw * dyaw * 0.9f));

                // Roll out 6 steps in world frame and accumulate spatial influence potential.
                var px = robotPos.X;
                var py = robotPos.Y;
                var yaw = robotYawRad;
                var clearancePenalty = 0f;
                var fieldBonus = 0f;

                if (influenceMap is not null)
                {
                    for (var s = 0; s < RolloutSteps; s++)
                    {
                        yaw += candYaw * stepDt;
                        var cosY = MathF.Cos(yaw);
                        var sinY = MathF.Sin(yaw);
                        px += ((candVx * cosY) - (vyClamped * sinY)) * stepDt;
                        py += ((candVx * sinY) + (vyClamped * cosY)) * stepDt;

                        var obstacle = influenceMap.SampleBilinear(InfluenceLayer.ObstacleRepulsion, px, py);
                        var slip = influenceMap.SampleBilinear(InfluenceLayer.SlipPenalty, px, py);
                        var attract = influenceMap.SampleBilinear(InfluenceLayer.WaypointAttraction, px, py);

                        clearancePenalty += (obstacle * 2.5f) + (slip * 1.1f);
                        fieldBonus += attract * 0.4f;
                    }
                }

                var totalScore = trackingScore + fieldBonus - clearancePenalty;
                if (totalScore > bestScore)
                {
                    bestScore = totalScore;
                    bestCmd = new PlanarVelocityCommand(candVx, vyClamped, candYaw);
                }
            }
        }

        return bestCmd;
    }
}

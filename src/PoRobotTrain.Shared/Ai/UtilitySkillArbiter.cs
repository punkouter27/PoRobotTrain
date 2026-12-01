namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Candidate high-level skills arbitrated by <see cref="UtilitySkillArbiter"/>.
/// </summary>
public enum RobotSkillId
{
    HoldCentre = 0,
    Walk = 1,
    Follow = 2,
    AlignKick = 3,
    RecoverStance = 4,
    CoolDown = 5
}

/// <summary>
/// Response-curve shape used to map a normalized [0, 1] input to a utility score.
/// </summary>
public enum ResponseCurveKind
{
    Linear = 0,
    Quadratic = 1,
    InverseQuadratic = 2,
    Logistic = 3
}

/// <summary>
/// Single normalized consideration evaluated without heap allocations.
/// </summary>
public readonly record struct UtilityConsideration(
    float Input,
    ResponseCurveKind Curve,
    float Slope,
    float Midpoint,
    float Weight);

/// <summary>
/// Snapshot of telemetry and goal signals fed into <see cref="UtilitySkillArbiter"/> at 10 Hz.
/// </summary>
public readonly record struct UtilityContext(
    float MaxJointTempRatio,
    float TrackingErrorNorm,
    float ComMarginNorm,
    float OperatorWalkDemand,
    float TargetVisibleConfidence,
    float BallKickReadiness);

/// <summary>
/// Result of a utility arbitration pass.
/// </summary>
public readonly record struct UtilityDecision(
    RobotSkillId SelectedSkill,
    float WinningScore,
    float RunnerUpScore);

/// <summary>
/// Enhancement #1: Utility AI — Skill &amp; Posture Arbitration.
/// Pure C# CPU target, zero-allocation <see cref="Span{T}"/> scoring, 10 Hz tick (&lt;0.05 ms).
/// </summary>
public sealed class UtilitySkillArbiter
{
    public const int SkillCount = 6;
    private readonly float _hysteresisBonus;

    public UtilitySkillArbiter(float hysteresisBonus = 0.05f)
    {
        _hysteresisBonus = Math.Clamp(hysteresisBonus, 0f, 0.25f);
    }

    public static float EvaluateCurve(in UtilityConsideration c)
    {
        var x = Math.Clamp(c.Input, 0f, 1f);
        var raw = c.Curve switch
        {
            ResponseCurveKind.Linear => c.Slope * (x - c.Midpoint) + 0.5f,
            ResponseCurveKind.Quadratic => MathF.Pow(x, MathF.Max(0.25f, c.Slope)),
            ResponseCurveKind.InverseQuadratic => 1f - MathF.Pow(x, MathF.Max(0.25f, c.Slope)),
            ResponseCurveKind.Logistic => 1f / (1f + MathF.Exp(-c.Slope * (x - c.Midpoint))),
            _ => x
        };
        return Math.Clamp(raw, 0f, 1f);
    }

    public static float CombineConsiderations(ReadOnlySpan<UtilityConsideration> considerations)
    {
        if (considerations.IsEmpty)
        {
            return 0f;
        }

        // Geometric compensation factor prevents penalizing actions with more considerations.
        var modificationFactor = 1f - (1f / considerations.Length);
        var product = 1f;
        var weightSum = 0f;

        for (var i = 0; i < considerations.Length; i++)
        {
            var c = considerations[i];
            var score = EvaluateCurve(in c);
            var makeUp = (1f - score) * modificationFactor;
            var compensated = score + (makeUp * score);
            var w = MathF.Max(0.01f, c.Weight);
            product *= MathF.Pow(MathF.Max(0.0001f, compensated), w);
            weightSum += w;
        }

        return Math.Clamp(MathF.Pow(product, 1f / MathF.Max(0.01f, weightSum)), 0f, 1f);
    }

    public UtilityDecision Evaluate(in UtilityContext ctx, RobotSkillId currentSkill, Span<float> scoresOut = default)
    {
        Span<float> scores = stackalloc float[SkillCount];

        // HoldCentre: safe default when demand is low and balance is nominal.
        ReadOnlySpan<UtilityConsideration> hold =
        [
            new(ctx.OperatorWalkDemand, ResponseCurveKind.InverseQuadratic, 1.5f, 0.5f, 1.0f),
            new(ctx.ComMarginNorm, ResponseCurveKind.Linear, 0.8f, 0.3f, 0.8f),
            new(ctx.MaxJointTempRatio, ResponseCurveKind.InverseQuadratic, 2.0f, 0.5f, 0.7f)
        ];
        scores[(int)RobotSkillId.HoldCentre] = CombineConsiderations(hold);

        // Walk: driven by operator velocity demand, gated by balance and temperature.
        ReadOnlySpan<UtilityConsideration> walk =
        [
            new(ctx.OperatorWalkDemand, ResponseCurveKind.Logistic, 8f, 0.25f, 1.4f),
            new(ctx.ComMarginNorm, ResponseCurveKind.Logistic, 6f, 0.35f, 1.0f),
            new(ctx.MaxJointTempRatio, ResponseCurveKind.InverseQuadratic, 3.0f, 0.5f, 0.9f)
        ];
        scores[(int)RobotSkillId.Walk] = CombineConsiderations(walk);

        // Follow: Level 3 camera-driven tracking when target is visible.
        ReadOnlySpan<UtilityConsideration> follow =
        [
            new(ctx.TargetVisibleConfidence, ResponseCurveKind.Logistic, 9f, 0.45f, 1.5f),
            new(ctx.ComMarginNorm, ResponseCurveKind.Logistic, 6f, 0.35f, 0.9f),
            new(ctx.MaxJointTempRatio, ResponseCurveKind.InverseQuadratic, 3.0f, 0.5f, 0.8f)
        ];
        scores[(int)RobotSkillId.Follow] = CombineConsiderations(follow);

        // AlignKick: Level 4 ball kick when ball readiness and balance are both high.
        ReadOnlySpan<UtilityConsideration> kick =
        [
            new(ctx.BallKickReadiness, ResponseCurveKind.Logistic, 10f, 0.6f, 1.6f),
            new(ctx.ComMarginNorm, ResponseCurveKind.Logistic, 8f, 0.5f, 1.2f),
            new(ctx.TrackingErrorNorm, ResponseCurveKind.InverseQuadratic, 2.0f, 0.5f, 0.8f)
        ];
        scores[(int)RobotSkillId.AlignKick] = CombineConsiderations(kick);

        // RecoverStance: spikes sharply when CoM margin drops or tracking error surges.
        ReadOnlySpan<UtilityConsideration> recover =
        [
            new(1f - ctx.ComMarginNorm, ResponseCurveKind.Logistic, 12f, 0.55f, 1.8f),
            new(ctx.TrackingErrorNorm, ResponseCurveKind.Logistic, 8f, 0.5f, 1.0f)
        ];
        scores[(int)RobotSkillId.RecoverStance] = CombineConsiderations(recover);

        // CoolDown: dominates when motor thermal ratio approaches limit.
        ReadOnlySpan<UtilityConsideration> coolDown =
        [
            new(ctx.MaxJointTempRatio, ResponseCurveKind.Logistic, 14f, 0.78f, 2.0f)
        ];
        scores[(int)RobotSkillId.CoolDown] = CombineConsiderations(coolDown);

        var currentIdx = (int)currentSkill;
        if ((uint)currentIdx < SkillCount)
        {
            scores[currentIdx] = Math.Min(1f, scores[currentIdx] + _hysteresisBonus);
        }

        if (scoresOut.Length >= SkillCount)
        {
            scores.CopyTo(scoresOut);
        }

        var bestIdx = 0;
        var bestScore = scores[0];
        var runnerUp = 0f;

        for (var i = 1; i < SkillCount; i++)
        {
            if (scores[i] > bestScore)
            {
                runnerUp = bestScore;
                bestScore = scores[i];
                bestIdx = i;
            }
            else if (scores[i] > runnerUp)
            {
                runnerUp = scores[i];
            }
        }

        return new UtilityDecision((RobotSkillId)bestIdx, bestScore, runnerUp);
    }
}

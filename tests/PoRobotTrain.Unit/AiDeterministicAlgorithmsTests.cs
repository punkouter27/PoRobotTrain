using System.Numerics;
using PoRobotTrain.Shared.Ai;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;
using Xunit;

namespace PoRobotTrain.Unit;

public sealed class AiDeterministicAlgorithmsTests
{
    [Fact]
    public void UtilitySkillArbiterSelectsCoolDownWhenMotorsHot()
    {
        var arbiter = new UtilitySkillArbiter();
        var ctx = new UtilityContext(
            MaxJointTempRatio: 0.95f,
            TrackingErrorNorm: 0.1f,
            ComMarginNorm: 0.85f,
            OperatorWalkDemand: 0.8f,
            TargetVisibleConfidence: 0.2f,
            BallKickReadiness: 0.1f);

        Span<float> scores = stackalloc float[UtilitySkillArbiter.SkillCount];
        var decision = arbiter.Evaluate(in ctx, RobotSkillId.Walk, scores);

        Assert.Equal(RobotSkillId.CoolDown, decision.SelectedSkill);
        Assert.True(decision.WinningScore > decision.RunnerUpScore);
    }

    [Fact]
    public void GoapKickPlannerBuildsEndToEndLevel4KickSequence()
    {
        var planner = new GoapKickPlanner();
        Span<GoapAction> plan = new GoapAction[16];

        var len = planner.Plan(
            GoapWorldState.Balanced,
            GoapWorldState.KickExecuted | GoapWorldState.Recovered,
            plan,
            out var cost);

        Assert.True(len >= 5);
        Assert.True(cost > 0f);
        Assert.Equal("SearchBall", plan[0].Name);
        Assert.Equal("PostKickRecover", plan[len - 1].Name);
    }

    [Fact]
    public void MctsDisturbanceSchedulerCompletesWithinFrameBudgetAndFindsAction()
    {
        var scheduler = new MctsDisturbanceScheduler(seed: 42u);
        var root = new RobustnessSurrogateState(0.02f, -0.01f, 0.1f, 0f, 0.8f, 1.2f);

        var result = scheduler.Search(in root, budgetMilliseconds: 1.5, maxIterations: 120);

        Assert.True(result.IterationsExecuted >= 16);
        Assert.InRange(result.EstimatedVulnerabilityScore, 0f, 1f);
        Assert.True(result.BestAction.ImpulseNs > 0f);
    }

    [Fact]
    public void SpatialInfluenceMapDiffusesAndSteersAwayFromObstacles()
    {
        var map = new SpatialInfluenceMap(width: 32, height: 32, cellSizeMeters: 0.25f);
        map.StampGaussian(InfluenceLayer.ObstacleRepulsion, 0.5f, 0f, 1.0f, 0.8f);
        map.StampGaussian(InfluenceLayer.WaypointAttraction, -1.0f, 0f, 1.0f, 1.2f);
        map.DiffuseAndDecay();

        var grad = map.SampleNetGradient(0f, 0f);
        Assert.True(grad.X < 0f, $"Expected negative X gradient away from obstacle at +X, got {grad.X}");
    }

    [Fact]
    public void TypedBlackboardDecaysConfidenceAndRecordsEventRing()
    {
        var bb = new TypedBlackboard();
        bb.SetVector(BlackboardKey.BallPosition, new Vector3(1.2f, 0.3f, 0.1f), confidence: 1.0f, halfLifeSeconds: 1.0f, nowTicks: 100);
        bb.TickDecay(dtSeconds: 1.0f);

        var entry = bb.Get(BlackboardKey.BallPosition);
        Assert.True(entry.HasValue);
        Assert.InRange(entry.Confidence, 0.45f, 0.55f);

        Span<BlackboardEvent> recent = stackalloc BlackboardEvent[4];
        var count = bb.CopyRecentEvents(recent);
        Assert.Equal(1, count);
        Assert.Equal(BlackboardKey.BallPosition, recent[0].Key);
    }

    [Fact]
    public void MarkovCommandPredictorLearnsDominantTransition()
    {
        var predictor = new MarkovCommandPredictor();
        for (var i = 0; i < 6; i++)
        {
            predictor.Record(OperatorCommandToken.WalkForward);
            predictor.Record(OperatorCommandToken.TurnLeft);
        }

        Span<PredictedCommand> top = stackalloc PredictedCommand[3];
        var count = predictor.PredictTopK(OperatorCommandToken.WalkForward, top);

        Assert.Equal(3, count);
        Assert.Equal(OperatorCommandToken.TurnLeft, top[0].Token);
        Assert.True(top[0].Probability > top[1].Probability);
    }

    [Fact]
    public void DwaVelocityFilterRespectsAccelBoundsAndAvoidsObstacle()
    {
        var map = new SpatialInfluenceMap(32, 32, 0.25f);
        map.StampGaussian(InfluenceLayer.ObstacleRepulsion, 0.6f, 0f, 1.0f, 0.7f);

        var dwa = new DwaVelocityFilter();
        var filtered = dwa.Filter(
            Vector2.Zero,
            0f,
            new PlanarVelocityCommand(0.2f, 0f, 0f),
            new PlanarVelocityCommand(0.8f, 0f, 0f),
            map,
            dtSeconds: 0.04f);

        Assert.True(filtered.Vx <= 0.25f + 1e-4f, "Must respect linear acceleration limit.");
    }

    [Fact]
    public void KinematicCapsuleLookaheadDetectsImminentNonAdjacentCollision()
    {
        var lookahead = new KinematicCapsuleLookahead(warningMarginMeters: 0.05f);
        ReadOnlySpan<LinkCapsule> capsules =
        [
            new(0, new Vector3(0f, 0f, 0f), new Vector3(0f, 0f, 0.4f), Vector3.Zero, 0.06f),
            new(4, new Vector3(0.15f, 0f, 0.2f), new Vector3(0.25f, 0f, 0.2f), new Vector3(-1.5f, 0f, 0f), 0.05f)
        ];

        var result = lookahead.Evaluate(capsules, lookaheadSeconds: 0.10f);
        Assert.True(result.IsWarning);
        Assert.True(result.IsImminentCollision);
        Assert.Equal(0, result.LinkA);
        Assert.Equal(4, result.LinkB);
    }

    [Fact]
    public void ThermalHysteresisArbiterAppliesSchmittTriggerAndDerating()
    {
        var arbiter = new ThermalHysteresisArbiter(emaAlpha: 1.0f, highTripC: 65f, lowClearC: 58f, hardLimitC: 80f);
        Span<float> temps = stackalloc float[ThermalHysteresisArbiter.MotorCount];
        temps.Fill(40f);
        temps[3] = 70f;

        var hot = arbiter.Update(temps, targetPolicyBlendAlpha: 1.0f, maxBlendRatePerStep: 0.1f);
        Assert.Equal(1, hot.TrippedMotorCount);
        Assert.Equal(3, hot.HottestMotorIndex);
        Assert.True(hot.MinDeratingScale < 1.0f);
        Assert.Equal(0.1f, hot.SmoothedPolicyBlendAlpha, 3);

        // Cooling to 60 C stays tripped until <= 58 C (hysteresis).
        temps[3] = 60f;
        var stillTripped = arbiter.Update(temps, targetPolicyBlendAlpha: 1.0f, maxBlendRatePerStep: 0.1f);
        Assert.Equal(1, stillTripped.TrippedMotorCount);

        temps[3] = 57f;
        var cleared = arbiter.Update(temps, targetPolicyBlendAlpha: 1.0f, maxBlendRatePerStep: 0.1f);
        Assert.Equal(0, cleared.TrippedMotorCount);
        Assert.Equal(1.0f, cleared.MinDeratingScale, 3);
    }

    [Fact]
    public void ContextSteeringSolverSteersAroundObstacleTowardTarget()
    {
        var solver = new ContextSteeringSolver();
        ReadOnlySpan<LocalObstacle> obstacles = [new(new Vector2(0.45f, 0.05f), 0.20f)];

        var output = solver.Solve(new Vector2(2.5f, 0f), obstacles);
        Assert.True(output.DesiredDirection.Length() > 0.99f);
        Assert.True(output.DesiredDirection.Y < 0f, "Should steer around obstacle shifted to +Y.");
    }

    [Fact]
    public void AiValidatorsRejectInvalidInputs()
    {
        var banterValidator = new BanterRequestValidator();
        Assert.False(banterValidator.Validate(new BanterRequest("", "calm", 35f)).IsValid);

        var bcValidator = new BcDemoUploadRequestValidator();
        Assert.False(bcValidator.Validate(new BcDemoUploadRequest("wave", 1, 26, 100, "abc")).IsValid);
        Assert.True(bcValidator.Validate(new BcDemoUploadRequest("wave", 50, 26, 1000, "abc12345")).IsValid);
    }
}

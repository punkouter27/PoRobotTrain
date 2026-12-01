using System.Diagnostics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Candidate adversarial disturbance impulse evaluated by <see cref="MctsDisturbanceScheduler"/>.
/// </summary>
public readonly record struct DisturbanceAction(
    float AngleRad,
    float ImpulseNs,
    float FrictionScale);

/// <summary>
/// Lightweight surrogate state of the R1 robot in the Robustness Lab.
/// </summary>
public readonly record struct RobustnessSurrogateState(
    float ComOffsetX,
    float ComOffsetY,
    float ComVelX,
    float ComVelY,
    float StabilityMargin,
    float GaitPhaseRad);

/// <summary>
/// Output from an anytime MCTS search budget.
/// </summary>
public readonly record struct MctsSearchResult(
    DisturbanceAction BestAction,
    int IterationsExecuted,
    float EstimatedVulnerabilityScore);

/// <summary>
/// Enhancement #3: Monte Carlo Tree Search (MCTS) — Adversarial Disturbance Scheduler.
/// Pure C# / Web Worker CPU target, flat arena-allocated struct nodes, Xoshiro128** PRNG,
/// anytime 1.5 ms frame budget (20 Hz decision emission).
/// </summary>
public sealed class MctsDisturbanceScheduler
{
    private const int ActionBranching = 8;
    private const int MaxArenaNodes = 512;
    private const float ExplorationC = 1.41421356f;

    private struct MctsNode
    {
        public RobustnessSurrogateState State;
        public int Parent;
        public int ActionIdx;
        public int FirstChild;
        public int ChildCount;
        public int Visits;
        public float TotalReward;
        public int Depth;
    }

    private static readonly DisturbanceAction[] ActionPalette =
    [
        new(0.0f, 12.0f, 0.85f),
        new(MathF.PI * 0.25f, 15.0f, 0.70f),
        new(MathF.PI * 0.50f, 18.0f, 0.60f),
        new(MathF.PI * 0.75f, 15.0f, 0.75f),
        new(MathF.PI * 1.00f, 14.0f, 0.80f),
        new(MathF.PI * 1.25f, 16.0f, 0.65f),
        new(MathF.PI * 1.50f, 18.0f, 0.55f),
        new(MathF.PI * 1.75f, 13.0f, 0.90f)
    ];

    private readonly MctsNode[] _arena = new MctsNode[MaxArenaNodes];
    private uint _s0;
    private uint _s1;
    private uint _s2;
    private uint _s3;

    public MctsDisturbanceScheduler(uint seed = 0x5EED_C0DEu)
    {
        _s0 = seed != 0 ? seed : 0x12345678u;
        _s1 = _s0 ^ 0x9E3779B9u;
        _s2 = (_s0 * 1664525u) + 1013904223u;
        _s3 = (_s1 * 22695477u) + 1u;
    }

    public MctsSearchResult Search(
        in RobustnessSurrogateState rootState,
        double budgetMilliseconds = 1.5,
        int maxIterations = 320)
    {
        var budgetTicks = (long)(Math.Max(0.1, budgetMilliseconds) * Stopwatch.Frequency / 1000.0);
        var startTick = Stopwatch.GetTimestamp();

        var nodeCount = 1;
        _arena[0] = new MctsNode
        {
            State = rootState,
            Parent = -1,
            ActionIdx = -1,
            FirstChild = -1,
            ChildCount = 0,
            Visits = 0,
            TotalReward = 0f,
            Depth = 0
        };

        var iterations = 0;
        while (iterations < maxIterations && (iterations < 16 || Stopwatch.GetTimestamp() - startTick < budgetTicks))
        {
            // 1. Selection
            var idx = 0;
            while (_arena[idx].ChildCount > 0)
            {
                idx = SelectUcbChild(idx);
            }

            // 2. Expansion
            if (_arena[idx].Visits > 0 && _arena[idx].Depth < 4 && nodeCount + ActionBranching <= MaxArenaNodes)
            {
                var firstChild = nodeCount;
                for (var a = 0; a < ActionBranching; a++)
                {
                    var next = StepSurrogate(_arena[idx].State, ActionPalette[a]);
                    _arena[nodeCount++] = new MctsNode
                    {
                        State = next,
                        Parent = idx,
                        ActionIdx = a,
                        FirstChild = -1,
                        ChildCount = 0,
                        Visits = 0,
                        TotalReward = 0f,
                        Depth = _arena[idx].Depth + 1
                    };
                }

                _arena[idx].FirstChild = firstChild;
                _arena[idx].ChildCount = ActionBranching;
                idx = firstChild + (int)(NextUInt() % ActionBranching);
            }

            // 3. Rollout (3-step fast surrogate)
            var simState = _arena[idx].State;
            for (var step = 0; step < 3; step++)
            {
                var randomAction = ActionPalette[NextUInt() % ActionBranching];
                simState = StepSurrogate(simState, randomAction);
            }

            var reward = EvaluateVulnerability(simState);

            // 4. Backpropagation
            var cursor = idx;
            while (cursor >= 0)
            {
                _arena[cursor].Visits++;
                _arena[cursor].TotalReward += reward;
                cursor = _arena[cursor].Parent;
            }

            iterations++;
        }

        if (_arena[0].ChildCount == 0)
        {
            return new MctsSearchResult(ActionPalette[0], iterations, 0f);
        }

        var bestChild = _arena[0].FirstChild;
        var bestMean = float.MinValue;
        for (var i = 0; i < _arena[0].ChildCount; i++)
        {
            var c = _arena[0].FirstChild + i;
            var mean = _arena[c].Visits > 0 ? _arena[c].TotalReward / _arena[c].Visits : 0f;
            if (mean > bestMean)
            {
                bestMean = mean;
                bestChild = c;
            }
        }

        return new MctsSearchResult(
            ActionPalette[_arena[bestChild].ActionIdx],
            iterations,
            Math.Clamp(bestMean, 0f, 1f));
    }

    private int SelectUcbChild(int parentIdx)
    {
        var first = _arena[parentIdx].FirstChild;
        var count = _arena[parentIdx].ChildCount;
        var logParent = MathF.Log(MathF.Max(1, _arena[parentIdx].Visits));

        var bestChild = first;
        var bestScore = float.MinValue;

        for (var i = 0; i < count; i++)
        {
            var c = first + i;
            if (_arena[c].Visits == 0)
            {
                return c;
            }

            var exploit = _arena[c].TotalReward / _arena[c].Visits;
            var explore = ExplorationC * MathF.Sqrt(logParent / _arena[c].Visits);
            var ucb = exploit + explore;
            if (ucb > bestScore)
            {
                bestScore = ucb;
                bestChild = c;
            }
        }

        return bestChild;
    }

    private static RobustnessSurrogateState StepSurrogate(in RobustnessSurrogateState s, in DisturbanceAction a)
    {
        const float dt = 0.05f;
        const float massKg = 25.0f;
        var dv = (a.ImpulseNs / massKg) / MathF.Max(0.3f, a.FrictionScale);
        var vx = (s.ComVelX * 0.90f) + (MathF.Cos(a.AngleRad) * dv);
        var vy = (s.ComVelY * 0.90f) + (MathF.Sin(a.AngleRad) * dv);
        var x = s.ComOffsetX + (vx * dt);
        var y = s.ComOffsetY + (vy * dt);

        // Single-support phase is most vulnerable to lateral impulses.
        var phase = (s.GaitPhaseRad + 0.6283f) % (2f * MathF.PI);
        var phaseVulnerability = 0.5f + (0.5f * MathF.Abs(MathF.Sin(phase)));
        var displacement = MathF.Sqrt((x * x) + (y * y));
        var margin = Math.Clamp(s.StabilityMargin - (displacement * 1.4f * phaseVulnerability), 0f, 1f);

        return new RobustnessSurrogateState(x, y, vx, vy, margin, phase);
    }

    private static float EvaluateVulnerability(in RobustnessSurrogateState s)
    {
        var speed = MathF.Sqrt((s.ComVelX * s.ComVelX) + (s.ComVelY * s.ComVelY));
        var raw = (1f - s.StabilityMargin) * 0.7f + Math.Clamp(speed * 0.35f, 0f, 0.3f);
        return Math.Clamp(raw, 0f, 1f);
    }

    private uint NextUInt()
    {
        var result = System.Numerics.BitOperations.RotateLeft(_s1 * 5u, 7) * 9u;
        var t = _s1 << 9;
        _s2 ^= _s0;
        _s3 ^= _s1;
        _s1 ^= _s2;
        _s0 ^= _s3;
        _s2 ^= t;
        _s3 = System.Numerics.BitOperations.RotateLeft(_s3, 11);
        return result;
    }
}

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// 64-bit world-state flags for Level 4 simulation-only ball-kick GOAP planning.
/// </summary>
[Flags]
public enum GoapWorldState : ulong
{
    None = 0,
    Balanced = 1UL << 0,
    BallVisible = 1UL << 1,
    NearBall = 1UL << 2,
    AlignedToGoal = 1UL << 3,
    KickExecuted = 1UL << 4,
    Recovered = 1UL << 5,
    PathClear = 1UL << 6
}

/// <summary>
/// Action definition for <see cref="GoapKickPlanner"/>.
/// </summary>
public readonly record struct GoapAction(
    string Name,
    GoapWorldState Preconditions,
    GoapWorldState AddEffects,
    GoapWorldState RemoveEffects,
    float Cost);

/// <summary>
/// Enhancement #2: Goal-Oriented Action Planning (GOAP) — Level 4 Ball-Kick Task Sequencer.
/// Pure C# CPU target, 64-bit bitmask states, fixed-capacity pooled A* search (&lt;0.4 ms, &lt;=5 Hz).
/// </summary>
public sealed class GoapKickPlanner
{
    private const int MaxNodes = 64;

    private struct SearchNode
    {
        public GoapWorldState State;
        public int ParentIndex;
        public int ActionIndex;
        public float GCost;
        public float FCost;
        public bool Closed;
    }

    private readonly GoapAction[] _actions;

    public GoapKickPlanner(GoapAction[]? customActions = null)
    {
        _actions = customActions ?? CreateDefaultLevel4Actions();
    }

    public static GoapAction[] CreateDefaultLevel4Actions() =>
    [
        new("RecoverBalance", GoapWorldState.None, GoapWorldState.Balanced | GoapWorldState.Recovered, GoapWorldState.AlignedToGoal, 1.0f),
        new("SearchBall", GoapWorldState.Balanced, GoapWorldState.BallVisible, GoapWorldState.None, 1.5f),
        new("ClearPath", GoapWorldState.Balanced | GoapWorldState.BallVisible, GoapWorldState.PathClear, GoapWorldState.None, 1.2f),
        new("ApproachBall", GoapWorldState.Balanced | GoapWorldState.BallVisible | GoapWorldState.PathClear, GoapWorldState.NearBall, GoapWorldState.None, 2.0f),
        new("OrbitAlign", GoapWorldState.Balanced | GoapWorldState.NearBall, GoapWorldState.AlignedToGoal, GoapWorldState.None, 1.4f),
        new("BlendKick", GoapWorldState.Balanced | GoapWorldState.NearBall | GoapWorldState.AlignedToGoal, GoapWorldState.KickExecuted, GoapWorldState.NearBall | GoapWorldState.AlignedToGoal | GoapWorldState.Recovered, 1.8f),
        new("PostKickRecover", GoapWorldState.KickExecuted, GoapWorldState.Balanced | GoapWorldState.Recovered, GoapWorldState.None, 0.9f)
    ];

    /// <summary>
    /// Computes the minimum-cost action sequence from <paramref name="currentState"/> to satisfy <paramref name="goalMask"/>.
    /// </summary>
    public int Plan(GoapWorldState currentState, GoapWorldState goalMask, Span<GoapAction> planBuffer, out float totalCost)
    {
        totalCost = 0f;
        if ((currentState & goalMask) == goalMask)
        {
            return 0;
        }

        Span<SearchNode> nodes = stackalloc SearchNode[MaxNodes];
        var nodeCount = 1;
        nodes[0] = new SearchNode
        {
            State = currentState,
            ParentIndex = -1,
            ActionIndex = -1,
            GCost = 0f,
            FCost = Heuristic(currentState, goalMask),
            Closed = false
        };

        var goalNodeIndex = -1;

        while (true)
        {
            var currentIdx = FindLowestOpenNode(nodes[..nodeCount]);
            if (currentIdx < 0)
            {
                break;
            }

            if ((nodes[currentIdx].State & goalMask) == goalMask)
            {
                goalNodeIndex = currentIdx;
                break;
            }

            nodes[currentIdx].Closed = true;
            var parentState = nodes[currentIdx].State;
            var parentG = nodes[currentIdx].GCost;

            for (var a = 0; a < _actions.Length; a++)
            {
                var action = _actions[a];
                if ((parentState & action.Preconditions) != action.Preconditions)
                {
                    continue;
                }

                var nextState = (parentState & ~action.RemoveEffects) | action.AddEffects;
                if (nextState == parentState)
                {
                    continue;
                }

                var tentativeG = parentG + action.Cost;
                var existingIdx = FindState(nodes[..nodeCount], nextState);

                if (existingIdx >= 0)
                {
                    if (!nodes[existingIdx].Closed && tentativeG < nodes[existingIdx].GCost)
                    {
                        nodes[existingIdx].ParentIndex = currentIdx;
                        nodes[existingIdx].ActionIndex = a;
                        nodes[existingIdx].GCost = tentativeG;
                        nodes[existingIdx].FCost = tentativeG + Heuristic(nextState, goalMask);
                    }
                }
                else if (nodeCount < MaxNodes)
                {
                    nodes[nodeCount++] = new SearchNode
                    {
                        State = nextState,
                        ParentIndex = currentIdx,
                        ActionIndex = a,
                        GCost = tentativeG,
                        FCost = tentativeG + Heuristic(nextState, goalMask),
                        Closed = false
                    };
                }
            }
        }

        if (goalNodeIndex < 0)
        {
            return 0;
        }

        totalCost = nodes[goalNodeIndex].GCost;

        // Reconstruct path in reverse into a small stack buffer, then copy forward.
        Span<int> reverseActions = stackalloc int[MaxNodes];
        var length = 0;
        var cursor = goalNodeIndex;
        while (cursor > 0 && length < MaxNodes)
        {
            reverseActions[length++] = nodes[cursor].ActionIndex;
            cursor = nodes[cursor].ParentIndex;
        }

        var written = Math.Min(length, planBuffer.Length);
        for (var i = 0; i < written; i++)
        {
            planBuffer[i] = _actions[reverseActions[length - 1 - i]];
        }

        return written;
    }

    private static float Heuristic(GoapWorldState state, GoapWorldState goalMask)
    {
        var missing = (ulong)(goalMask & ~state);
        return System.Numerics.BitOperations.PopCount(missing);
    }

    private static int FindLowestOpenNode(ReadOnlySpan<SearchNode> nodes)
    {
        var bestIdx = -1;
        var bestF = float.MaxValue;
        for (var i = 0; i < nodes.Length; i++)
        {
            if (!nodes[i].Closed && nodes[i].FCost < bestF)
            {
                bestF = nodes[i].FCost;
                bestIdx = i;
            }
        }

        return bestIdx;
    }

    private static int FindState(ReadOnlySpan<SearchNode> nodes, GoapWorldState state)
    {
        for (var i = 0; i < nodes.Length; i++)
        {
            if (nodes[i].State == state)
            {
                return i;
            }
        }

        return -1;
    }
}

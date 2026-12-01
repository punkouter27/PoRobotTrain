namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Canonical operator command tokens tracked by <see cref="MarkovCommandPredictor"/>.
/// </summary>
public enum OperatorCommandToken
{
    Stop = 0,
    WalkForward = 1,
    WalkBackward = 2,
    StrafeLeft = 3,
    StrafeRight = 4,
    TurnLeft = 5,
    TurnRight = 6,
    HeadSweep = 7,
    WaveRight = 8,
    HoldCentre = 9,
    FollowStart = 10,
    KickAlign = 11,
    KickExecute = 12,
    PoseBow = 13,
    PoseSalute = 14,
    EmergencyDamp = 15
}

/// <summary>
/// Predicted next operator command and its posterior probability.
/// </summary>
public readonly record struct PredictedCommand(OperatorCommandToken Token, float Probability);

/// <summary>
/// Enhancement #6: Markov Chain Operator-Pattern Predictor — Command Anticipation.
/// Pure C# CPU target, 16x16 dense Laplace-smoothed transition matrix with exponential forgetting (alpha = 0.98),
/// event-driven (&lt;0.02 ms).
/// </summary>
public sealed class MarkovCommandPredictor
{
    public const int TokenCount = 16;
    private readonly float[] _transitions = new float[TokenCount * TokenCount];
    private readonly float _forgettingFactor;
    private readonly float _laplaceAlpha;
    private int _lastToken = -1;

    public MarkovCommandPredictor(float forgettingFactor = 0.98f, float laplaceAlpha = 0.25f)
    {
        _forgettingFactor = Math.Clamp(forgettingFactor, 0.5f, 1.0f);
        _laplaceAlpha = MathF.Max(0.01f, laplaceAlpha);
    }

    public void Record(OperatorCommandToken token)
    {
        var current = (int)token;
        if ((uint)current >= TokenCount)
        {
            return;
        }

        if (_lastToken >= 0)
        {
            var rowOffset = _lastToken * TokenCount;
            for (var c = 0; c < TokenCount; c++)
            {
                _transitions[rowOffset + c] *= _forgettingFactor;
            }

            _transitions[rowOffset + current] += 1.0f;
        }

        _lastToken = current;
    }

    public int PredictTopK(OperatorCommandToken fromToken, Span<PredictedCommand> output)
    {
        var row = (int)fromToken;
        if ((uint)row >= TokenCount || output.IsEmpty)
        {
            return 0;
        }

        var rowOffset = row * TokenCount;
        var sum = _laplaceAlpha * TokenCount;
        for (var c = 0; c < TokenCount; c++)
        {
            sum += _transitions[rowOffset + c];
        }

        var k = Math.Min(output.Length, TokenCount);
        Span<bool> used = stackalloc bool[TokenCount];

        for (var slot = 0; slot < k; slot++)
        {
            var bestIdx = -1;
            var bestVal = -1f;
            for (var c = 0; c < TokenCount; c++)
            {
                if (used[c])
                {
                    continue;
                }

                var val = _transitions[rowOffset + c] + _laplaceAlpha;
                if (val > bestVal)
                {
                    bestVal = val;
                    bestIdx = c;
                }
            }

            if (bestIdx < 0)
            {
                return slot;
            }

            used[bestIdx] = true;
            output[slot] = new PredictedCommand((OperatorCommandToken)bestIdx, bestVal / sum);
        }

        return k;
    }

    public void Reset()
    {
        Array.Clear(_transitions);
        _lastToken = -1;
    }
}

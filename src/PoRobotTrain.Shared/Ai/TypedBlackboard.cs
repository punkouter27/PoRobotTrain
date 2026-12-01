using System.Numerics;

namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Fixed enum keys for zero-allocation indexing into <see cref="TypedBlackboard"/>.
/// </summary>
public enum BlackboardKey
{
    BallPosition = 0,
    TargetPosition = 1,
    MaxMotorTempC = 2,
    ThermalTrendCPerSec = 3,
    ComMargin = 4,
    ActiveSkillId = 5,
    LastSafetyTripCode = 6,
    OperatorIntentId = 7,
    AnomalyScore = 8
}

/// <summary>
/// Single typed slot stored inside <see cref="TypedBlackboard"/>.
/// </summary>
public struct BlackboardEntry
{
    public Vector3 VectorValue { get; set; }
    public float ScalarValue { get; set; }
    public int IntValue { get; set; }
    public float Confidence { get; set; }
    public float HalfLifeSeconds { get; set; }
    public long UpdatedAtTicks { get; set; }
    public bool HasValue { get; set; }
}

/// <summary>
/// Immutable event record stored in the blackboard ring buffer.
/// </summary>
public readonly record struct BlackboardEvent(
    long TimestampTicks,
    BlackboardKey Key,
    float ScalarValue,
    int IntValue);

/// <summary>
/// Enhancement #5: Typed Blackboard Memory — Multi-Sensor &amp; Telemetry Fusion.
/// Pure C# CPU target, enum-indexed fixed array, exponential confidence decay, 64-entry event ring (50 Hz, &lt;0.03 ms).
/// </summary>
public sealed class TypedBlackboard
{
    public const int SlotCount = 9;
    public const int EventRingCapacity = 64;

    private readonly BlackboardEntry[] _entries = new BlackboardEntry[SlotCount];
    private readonly BlackboardEvent[] _events = new BlackboardEvent[EventRingCapacity];
    private int _eventHead;
    private int _eventCount;

    public void SetScalar(BlackboardKey key, float value, float confidence, float halfLifeSeconds, long nowTicks)
    {
        ref var entry = ref _entries[(int)key];
        entry.ScalarValue = value;
        entry.Confidence = Math.Clamp(confidence, 0f, 1f);
        entry.HalfLifeSeconds = MathF.Max(0.05f, halfLifeSeconds);
        entry.UpdatedAtTicks = nowTicks;
        entry.HasValue = true;
        PushEvent(new BlackboardEvent(nowTicks, key, value, entry.IntValue));
    }

    public void SetVector(BlackboardKey key, Vector3 value, float confidence, float halfLifeSeconds, long nowTicks)
    {
        ref var entry = ref _entries[(int)key];
        entry.VectorValue = value;
        entry.Confidence = Math.Clamp(confidence, 0f, 1f);
        entry.HalfLifeSeconds = MathF.Max(0.05f, halfLifeSeconds);
        entry.UpdatedAtTicks = nowTicks;
        entry.HasValue = true;
        PushEvent(new BlackboardEvent(nowTicks, key, value.Length(), entry.IntValue));
    }

    public void SetInt(BlackboardKey key, int value, float confidence, float halfLifeSeconds, long nowTicks)
    {
        ref var entry = ref _entries[(int)key];
        entry.IntValue = value;
        entry.Confidence = Math.Clamp(confidence, 0f, 1f);
        entry.HalfLifeSeconds = MathF.Max(0.05f, halfLifeSeconds);
        entry.UpdatedAtTicks = nowTicks;
        entry.HasValue = true;
        PushEvent(new BlackboardEvent(nowTicks, key, entry.ScalarValue, value));
    }

    /// <summary>
    /// Decays confidence across all populated slots using exponential half-life.
    /// </summary>
    public void TickDecay(float dtSeconds)
    {
        if (dtSeconds <= 0f)
        {
            return;
        }

        const float ln2 = 0.69314718f;
        for (var i = 0; i < _entries.Length; i++)
        {
            ref var entry = ref _entries[i];
            if (!entry.HasValue || entry.Confidence <= 0f)
            {
                continue;
            }

            var decay = MathF.Exp(-ln2 * (dtSeconds / entry.HalfLifeSeconds));
            entry.Confidence *= decay;
            if (entry.Confidence < 0.001f)
            {
                entry.Confidence = 0f;
            }
        }
    }

    public BlackboardEntry Get(BlackboardKey key) => _entries[(int)key];

    public int CopyRecentEvents(Span<BlackboardEvent> destination)
    {
        var count = Math.Min(_eventCount, destination.Length);
        for (var i = 0; i < count; i++)
        {
            var idx = (_eventHead - 1 - i + EventRingCapacity) % EventRingCapacity;
            destination[i] = _events[idx];
        }

        return count;
    }

    private void PushEvent(in BlackboardEvent ev)
    {
        _events[_eventHead] = ev;
        _eventHead = (_eventHead + 1) % EventRingCapacity;
        if (_eventCount < EventRingCapacity)
        {
            _eventCount++;
        }
    }
}

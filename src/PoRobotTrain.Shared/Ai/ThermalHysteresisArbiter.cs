namespace PoRobotTrain.Shared.Ai;

/// <summary>
/// Per-motor thermal state tracked by <see cref="ThermalHysteresisArbiter"/>.
/// </summary>
public struct ThermalFilterState
{
    public float FilteredTempC { get; set; }
    public bool IsHotTripped { get; set; }
    public float DeratingScale { get; set; }
    public bool Initialized { get; set; }
}

/// <summary>
/// Summary emitted after a 50 Hz thermal hysteresis pass across all 26 Unitree R1 motors.
/// </summary>
public readonly record struct ThermalArbiterSummary(
    float MinDeratingScale,
    float PeakFilteredTempC,
    int HottestMotorIndex,
    int TrippedMotorCount,
    float SmoothedPolicyBlendAlpha);

/// <summary>
/// Enhancement #9: Alpha-Beta Hysteresis &amp; Thermal Derating Arbiter.
/// Pure C# CPU target, 26-motor struct array, EMA filter + Schmitt-trigger hysteresis + linear [0.2, 1.0] derating (50 Hz, &lt;0.02 ms).
/// </summary>
public sealed class ThermalHysteresisArbiter
{
    public const int MotorCount = 26;

    private readonly ThermalFilterState[] _motors = new ThermalFilterState[MotorCount];
    private readonly float _emaAlpha;
    private readonly float _highTripC;
    private readonly float _lowClearC;
    private readonly float _hardLimitC;
    private float _blendAlpha;

    public ThermalHysteresisArbiter(
        float emaAlpha = 0.15f,
        float highTripC = 65.0f,
        float lowClearC = 58.0f,
        float hardLimitC = 80.0f)
    {
        _emaAlpha = Math.Clamp(emaAlpha, 0.01f, 1.0f);
        _highTripC = highTripC;
        _lowClearC = MathF.Min(lowClearC, highTripC - 1.0f);
        _hardLimitC = MathF.Max(hardLimitC, highTripC + 5.0f);
        for (var i = 0; i < MotorCount; i++)
        {
            _motors[i].DeratingScale = 1.0f;
        }
    }

    public ReadOnlySpan<ThermalFilterState> MotorStates => _motors;

    public ThermalArbiterSummary Update(
        ReadOnlySpan<float> motorTempsC,
        float targetPolicyBlendAlpha,
        float maxBlendRatePerStep = 0.05f)
    {
        var count = Math.Min(motorTempsC.Length, MotorCount);
        var minScale = 1.0f;
        var peakTemp = float.MinValue;
        var hottestIdx = -1;
        var tripped = 0;

        for (var i = 0; i < count; i++)
        {
            ref var state = ref _motors[i];
            var sample = motorTempsC[i];

            if (!state.Initialized)
            {
                state.FilteredTempC = sample;
                state.Initialized = true;
            }
            else
            {
                state.FilteredTempC += _emaAlpha * (sample - state.FilteredTempC);
            }

            // Schmitt-trigger hysteresis prevents rapid warning/derating chatter.
            if (!state.IsHotTripped && state.FilteredTempC >= _highTripC)
            {
                state.IsHotTripped = true;
            }
            else if (state.IsHotTripped && state.FilteredTempC <= _lowClearC)
            {
                state.IsHotTripped = false;
            }

            if (state.IsHotTripped)
            {
                tripped++;
                var t = Math.Clamp((state.FilteredTempC - _lowClearC) / (_hardLimitC - _lowClearC), 0f, 1f);
                state.DeratingScale = Math.Clamp(1.0f - (0.8f * t), 0.2f, 1.0f);
            }
            else
            {
                state.DeratingScale = 1.0f;
            }

            if (state.DeratingScale < minScale)
            {
                minScale = state.DeratingScale;
            }

            if (state.FilteredTempC > peakTemp)
            {
                peakTemp = state.FilteredTempC;
                hottestIdx = i;
            }
        }

        // Slew-rate limit policy blend alpha to eliminate abrupt torque discontinuities.
        var clampedTarget = Math.Clamp(targetPolicyBlendAlpha, 0f, 1f);
        var delta = Math.Clamp(clampedTarget - _blendAlpha, -maxBlendRatePerStep, maxBlendRatePerStep);
        _blendAlpha = Math.Clamp(_blendAlpha + delta, 0f, 1f);

        return new ThermalArbiterSummary(
            minScale,
            hottestIdx >= 0 ? peakTemp : 0f,
            hottestIdx,
            tripped,
            _blendAlpha);
    }
}

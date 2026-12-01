using System.Globalization;

namespace PoRobotTrain.Client.Services;

/// <summary>Shared formatting helpers used across Blazor operator pages.</summary>
public static class UiFormat
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static readonly string[] CodedHeadSkills = ["neck_turn", "neck_nod"];

    /// <summary>Strip the "Trained: " prefix used by the service for trained skill labels.</summary>
    public static string Plain(string? desc) =>
        desc is not null && desc.StartsWith("Trained: ", StringComparison.Ordinal) && desc.Length > 9
            ? char.ToUpperInvariant(desc[9]) + desc[10..]
            : desc ?? string.Empty;

    public static string Accuracy(double? err) => err switch
    {
        null => "—",
        < 1.0 => $"excellent ({err.Value.ToString("0.0", Inv)}°)",
        < 2.0 => $"good ({err.Value.ToString("0.0", Inv)}°)",
        < 4.0 => $"fair ({err.Value.ToString("0.0", Inv)}°)",
        _ => $"poor ({err.Value.ToString("0.0", Inv)}°)",
    };

    public static string ShortDate(string? iso) =>
        string.IsNullOrEmpty(iso) ? "—" : iso.Replace('T', ' ');

    public static string Deg(double? v) =>
        v is double d ? $"{d.ToString("0.0", Inv)}°" : "—";

    public static string Duration(double s) =>
        s < 60 ? $"{s.ToString("0", Inv)}s" : $"{(int)(s / 60)}m {(int)(s % 60):00}s";

    /// <summary>How old a reading is, in words: "live", "40 s ago", "12 min ago", "1 h 19 min ago", "3 d ago".</summary>
    public static string Age(double seconds) => seconds switch
    {
        < 2 => "live",
        < 90 => $"{seconds.ToString("0", Inv)} s ago",
        < 3600 => $"{(int)(seconds / 60)} min ago",
        < 86400 => (int)(seconds % 3600 / 60) is var m and > 0 ? $"{(int)(seconds / 3600)} h {m} min ago" : $"{(int)(seconds / 3600)} h ago",
        _ => $"{(int)(seconds / 86400)} d ago",
    };

    /// <summary>The training device in one word ("cuda", "cpu", "GPU"); the trainer sometimes logs the full CPU/GPU name.</summary>
    public static string ShortDevice(string? device) => device switch
    {
        null or "" => string.Empty,
        { Length: <= 8 } d => d,
        var d when d.Contains("NVIDIA", StringComparison.OrdinalIgnoreCase) || d.Contains("GPU", StringComparison.OrdinalIgnoreCase) => "GPU",
        _ => "CPU",
    };

    /// <summary>Shorten snake_case joint names (e.g. "left_shoulder_pitch_joint" -> "L shoulder pitch").</summary>
    public static string ShortJoint(string joint)
    {
        var s = joint.Replace("_joint", "", StringComparison.Ordinal)
            .Replace("left_", "L ", StringComparison.Ordinal)
            .Replace("right_", "R ", StringComparison.Ordinal)
            .Replace('_', ' ');
        return s.Length > 0 ? char.ToUpperInvariant(s[0]) + s[1..] : s;
    }
}

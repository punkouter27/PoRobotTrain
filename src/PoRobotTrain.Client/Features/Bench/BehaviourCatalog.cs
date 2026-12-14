using System.Globalization;
using PoRobotTrain.Client.Services;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Client.Features.Bench;

/// <summary>
/// Every behaviour the Run page can play, grouped by where the R1 has to be (owner 2026-12-07): 1 on the stand
/// (coded head moves, trained head skills, gantry brains), 2 lying down (supine brains), 3 open field (free-standing
/// brains, which still reach the floor through the gate's bring-up stages). A pick is keyed "skill:&lt;id&gt;" or
/// "brain:&lt;path&gt;".
/// </summary>
public static class BehaviourCatalog
{
    public const string Stand = "stand";
    public const string Lying = "lying";
    public const string Field = "field";

    public static readonly (string Id, string Title, string Short, string Hint)[] Groups =
    [
        (Stand, "1 · ON STAND", "On stand", "The R1 hangs on its stand, feet off the floor"),
        (Lying, "2 · LYING DOWN", "Lying down", "The R1 lies flat on its back on the floor"),
        (Field, "3 · HOLD STANDING", "Hold standing", "Hold the R1 vertically standing on the floor (supported through the 3 s ramp, then balances)"),
    ];

    public static string ShortOf(string group) => Groups.First(g => g.Id == group).Short;

    public static string HintOf(string group) => Groups.First(g => g.Id == group).Hint;

    /// <summary>One row of the dropdown: a group title (disabled) or a behaviour.</summary>
    public sealed record Item(
        string Key,
        string Text,
        string Group,
        bool Disabled,
        bool Header,
        string? Why = null,
        string? ShortName = null,
        string? Category = null,
        string? Motors = null,
        string? Subtitle = null);

    public static string SkillKey(string id) => "skill:" + id;

    public static string BrainKey(string path) => "brain:" + path;

    public static bool IsSkill(string? key) => key?.StartsWith("skill:", StringComparison.Ordinal) == true;

    public static bool IsBrain(string? key) => key?.StartsWith("brain:", StringComparison.Ordinal) == true;

    public static string? IdOf(string? key) => key is null ? null : key[(key.IndexOf(':') + 1)..];

    /// <summary>A brain's group from the posture it was trained in (policy.json "posture").</summary>
    public static string GroupOf(UniteBrainDto b) => b.Posture switch
    {
        "gantry" => Stand,
        "supine" => Lying,
        _ => Field, // "standing": every pre-v3.2 brain, free base on the floor
    };

    /// <summary>The group a pick belongs to; head skills always run on the stand.</summary>
    public static string GroupOf(string? key, IEnumerable<UniteBrainDto> brains) =>
        IsBrain(key) && brains.FirstOrDefault(b => b.Path == IdOf(key)) is { } b ? GroupOf(b) : Stand;

    /// <summary>Human-readable label for a UNITE brain (e.g. "gantry_hold" -> "Gantry Hold").</summary>
    public static string FriendlyName(UniteBrainDto b)
    {
        var raw = string.IsNullOrWhiteSpace(b.Skill) ? b.Name : b.Skill;
        var clean = raw.Replace('_', ' ').Trim();
        return CultureInfo.InvariantCulture.TextInfo.ToTitleCase(clean.ToLowerInvariant());
    }

    public static int PlayableCount(string group, IEnumerable<BehaviourInfoDto> behaviours, IEnumerable<UniteBrainDto> brains)
    {
        var count = brains.Count(b => b.Playable && GroupOf(b) == group);
        if (group == Stand)
        {
            count += behaviours.Count(b => (b.Kind == "trained" && b.Ready) || UiFormat.CodedHeadSkills.Contains(b.Id));
        }
        return count;
    }

    public static List<Item> Build(
        IEnumerable<BehaviourInfoDto> behaviours,
        IEnumerable<UniteBrainDto> brains,
        IEnumerable<SkillInfoDto>? skills = null,
        string? environment = null)
    {
        var rows = new List<Item>();
        var skillMap = (skills ?? []).ToDictionary(s => s.Id, StringComparer.OrdinalIgnoreCase);
        var heads = behaviours.Where(b => (b.Kind == "trained" && b.Ready) || UiFormat.CodedHeadSkills.Contains(b.Id)).ToList();
        var targetGroups = string.IsNullOrEmpty(environment)
            ? Groups
            : Groups.Where(g => g.Id == environment).ToArray();

        foreach (var (id, title, _, _) in targetGroups)
        {
            var brainItems = brains
                .Where(b => GroupOf(b) == id)
                .OrderBy(b => FriendlyName(b), StringComparer.OrdinalIgnoreCase)
                .Select(b => new Item(
                    BrainKey(b.Path),
                    $"{FriendlyName(b)} · whole-body ({b.Name}){(b.Playable ? string.Empty : " (needs training)")}",
                    id,
                    !b.Playable,
                    false,
                    b.Playable ? null : b.WhyNotPlayable,
                    FriendlyName(b),
                    "Whole-body",
                    "26/26",
                    b.Playable ? b.Name : "needs training"))
                .ToList();

            if (id == Stand)
            {
                var headItems = heads.Select(b =>
                {
                    var locked = b.Kind == "trained" && !b.Ready;
                    var kind = b.Kind == "trained" ? "head skill" : "coded head move";
                    var cat = b.Kind == "trained" ? "Head skill" : "Coded";
                    var poweredCount = skillMap.TryGetValue(b.Id, out var sk) ? sk.Powered.Count : 1;
                    var motors = $"{poweredCount}/26";
                    return new Item(
                        SkillKey(b.Id),
                        $"{b.Label} · {kind}{(locked ? " (needs training)" : string.Empty)}",
                        id,
                        locked,
                        false,
                        locked ? "Needs training: open Library to inspect" : null,
                        b.Label,
                        cat,
                        motors,
                        locked ? "needs training" : b.PrimaryLabel.Replace('_', ' '));
                }).ToList();

                rows.Add(new Item("group:stand-head", "1 · ON STAND · HEAD & PARTIAL (1–2 JOINTS)", id, true, true));
                rows.AddRange(headItems.Count > 0 ? headItems : [new Item("none:stand-head", "nothing here yet", id, true, false)]);

                rows.Add(new Item("group:stand-body", "1 · ON STAND · FULL-BODY (26 JOINTS)", id, true, true));
                rows.AddRange(brainItems.Count > 0 ? brainItems : [new Item("none:stand-body", "nothing here yet", id, true, false)]);
            }
            else
            {
                var heading = id == Lying ? "2 · LYING DOWN · FULL-BODY" : "3 · HOLD STANDING · FULL-BODY BALANCE";
                var emptyText = id == Field
                    ? "No hold-standing brains installed yet (export a standing brain from PoPunkouterSoftware)"
                    : "nothing here yet";
                rows.Add(new Item("group:" + id, string.IsNullOrEmpty(environment) ? title : heading, id, true, true));
                rows.AddRange(brainItems.Count > 0 ? brainItems : [new Item("none:" + id, emptyText, id, true, false)]);
            }
        }
        return rows;
    }
}

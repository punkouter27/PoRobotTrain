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
        (Stand, "1 · ON THE STAND", "On the stand", "The R1 hangs on its stand, feet off the floor"),
        (Lying, "2 · LYING DOWN", "Lying down", "The R1 lies flat on its back on the floor"),
        (Field, "3 · OPEN FIELD", "Open field", "The R1 stands free on the floor: reached through the bring-up stages, gantry first"),
    ];

    public static string ShortOf(string group) => Groups.First(g => g.Id == group).Short;

    public static string HintOf(string group) => Groups.First(g => g.Id == group).Hint;

    /// <summary>One row of the dropdown: a group title (disabled) or a behaviour.</summary>
    public sealed record Item(string Key, string Text, string Group, bool Disabled, bool Header, string? Why = null);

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

    public static List<Item> Build(IEnumerable<BehaviourInfoDto> behaviours, IEnumerable<UniteBrainDto> brains)
    {
        var rows = new List<Item>();
        var heads = behaviours.Where(b => b.Kind == "trained" || UiFormat.CodedHeadSkills.Contains(b.Id)).ToList();
        foreach (var (id, title, _, _) in Groups)
        {
            var items = new List<Item>();
            if (id == Stand)
            {
                items.AddRange(heads.Select(b =>
                {
                    var locked = b.Kind == "trained" && !b.Ready;
                    var kind = b.Kind == "trained" ? "head skill" : "coded head move";
                    return new Item(SkillKey(b.Id), $"{b.Label} · {kind}{(locked ? " (needs training)" : string.Empty)}", id, locked, false,
                        locked ? "Needs training: open Library to inspect" : null);
                }));
            }
            items.AddRange(brains.Where(b => GroupOf(b) == id).OrderBy(b => b.Skill ?? b.Name, StringComparer.OrdinalIgnoreCase).Select(b =>
                new Item(BrainKey(b.Path), $"{b.Skill ?? b.Name} · brain {b.Name}{(b.Playable ? string.Empty : " (needs training)")}", id, !b.Playable, false,
                    b.Playable ? null : b.WhyNotPlayable)));
            rows.Add(new Item("group:" + id, title, id, true, true));
            rows.AddRange(items.Count > 0 ? items : [new Item("none:" + id, "nothing here yet", id, true, false)]);
        }
        return rows;
    }
}

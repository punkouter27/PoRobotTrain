using FluentValidation;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Shared.Validation;

/// <summary>
/// Motion editor rules, the same ones the behaviour service enforces (RobotControl/behaviours/motions.py NAME_RE), so
/// the operator sees them inline before a save is refused. Registered by type in the Client Program.cs (no assembly scanning).
/// </summary>
public sealed class MotionClipValidator : AbstractValidator<MotionClipDto>
{
    public MotionClipValidator()
    {
        RuleFor(c => c.Name)
            .NotEmpty().WithMessage("Give the motion a name.")
            .Matches("^[a-z0-9][a-z0-9_]{0,39}$")
            .WithMessage("Name: 1-40 lower-case letters, digits or _, starting with a letter or digit.");
        RuleFor(c => c.Title).MaximumLength(80).WithMessage("Title: 80 characters at most.");
        RuleFor(c => c.Description).MaximumLength(500).WithMessage("Description: 500 characters at most.");
        RuleFor(c => c.Keyframes).NotEmpty().WithMessage("Add at least one keyframe.");
    }
}

/// <summary>Connection profile rules, mirroring RobotControl/behaviours/ops.py ProfileStore.upsert.</summary>
public sealed class ConnectionProfileValidator : AbstractValidator<ConnectionProfileDto>
{
    public ConnectionProfileValidator()
    {
        RuleFor(p => p.Name)
            .Matches("^[A-Za-z0-9_-]{1,32}$").WithMessage("Name: 1-32 letters, digits, - or _.");
        RuleFor(p => p.Target)
            .Must(t => t is "real" or "urlab" or "sim").WithMessage("Target must be real, urlab or sim.");
        RuleFor(p => p.Host)
            .Matches("^[A-Za-z0-9.:-]{1,253}$").WithMessage("Host: a hostname or IP address.");
        RuleFor(p => p.Port)
            .InclusiveBetween(1, 65535).WithMessage("Port must be 1-65535.");
    }
}

/// <summary>Gate 3 (docs/prd.md E2), mirroring RobotControl/behaviours/promotion.py: a note of at most 300 characters.</summary>
public sealed class VerifySkillRequestValidator : AbstractValidator<VerifySkillRequest>
{
    public VerifySkillRequestValidator()
    {
        RuleFor(r => r.Behaviour).NotEmpty().WithMessage("Pick a skill.");
        RuleFor(r => r.Version).GreaterThan(0).WithMessage("Pick a training session.");
        RuleFor(r => r.Note).MaximumLength(300).WithMessage("Note: 300 characters at most.");
    }
}

/// <summary>Rejecting needs a reason (3-300 characters), so the next training session knows what to fix.</summary>
public sealed class RejectSkillRequestValidator : AbstractValidator<RejectSkillRequest>
{
    public RejectSkillRequestValidator()
    {
        RuleFor(r => r.Behaviour).NotEmpty().WithMessage("Pick a skill.");
        RuleFor(r => r.Version).GreaterThan(0).WithMessage("Pick a training session.");
        RuleFor(r => (r.Note ?? string.Empty).Trim())
            .MinimumLength(3).WithMessage("Say why (at least 3 characters).")
            .MaximumLength(300).WithMessage("Reason: 300 characters at most.")
            .OverridePropertyName(nameof(RejectSkillRequest.Note));
    }
}

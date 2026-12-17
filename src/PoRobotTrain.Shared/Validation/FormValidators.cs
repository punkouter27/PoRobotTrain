using FluentValidation;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Shared.Validation;

/// <summary>Gate 3 (docs/prd.md), mirroring RobotControl/behaviours/promotion.py: a note of at most 300 characters.</summary>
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

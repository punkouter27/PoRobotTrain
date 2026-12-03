using FluentValidation;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Shared.Validation;

// Taught-pose and gap-check rules (docs/sim_features.md), the same ranges the behaviour service enforces, so the
// operator sees them inline before a request is refused. Registered by type in the Client Program.cs.

/// <summary>#14: same rule as behaviours/taught_poses.py.</summary>
public sealed class TaughtPoseRequestValidator : AbstractValidator<TaughtPoseRequest>
{
    public TaughtPoseRequestValidator()
    {
        RuleFor(r => r.Name)
            .Matches("^[A-Za-z0-9 _-]{1,32}$").WithMessage("Name: 1-32 letters, digits, spaces, - or _.");
        RuleFor(r => r.Name)
            .Must(n => !string.IsNullOrWhiteSpace(n)).WithMessage("Give the pose a name.");
        RuleFor(r => r.YawDeg)
            .InclusiveBetween(-30.0, 30.0).WithMessage("Head yaw must be -30 to 30°.");
        RuleFor(r => r.PitchDeg)
            .InclusiveBetween(-15.0, 20.0).WithMessage("Head pitch must be -15 to 20°.");
    }
}

/// <summary>#4: two different log files (names only, no paths) and a tolerance.</summary>
public sealed class GapRequestValidator : AbstractValidator<GapRequest>
{
    private const string FileRule = "^[A-Za-z0-9_.-]{1,200}$";

    public GapRequestValidator()
    {
        RuleFor(r => r.A)
            .Matches(FileRule).WithMessage("Pick run A.");
        RuleFor(r => r.B)
            .Matches(FileRule).WithMessage("Pick run B.");
        RuleFor(r => r.B)
            .NotEqual(r => r.A).When(r => !string.IsNullOrEmpty(r.A)).WithMessage("Pick two different runs.");
        RuleFor(r => r.TolDeg)
            .InclusiveBetween(0.1, 90.0).WithMessage("Tolerance must be 0.1-90°.");
    }
}

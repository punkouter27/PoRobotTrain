using FluentValidation;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Shared.Validation;

public sealed class BanterRequestValidator : AbstractValidator<BanterRequest>
{
    public BanterRequestValidator()
    {
        RuleFor(x => x.EventType).NotEmpty().MaximumLength(64);
        RuleFor(x => x.Mood).NotEmpty().MaximumLength(32);
        RuleFor(x => x.PeakMotorTempC).InclusiveBetween(-20f, 150f);
    }
}

public sealed class CurriculumGenerationRequestValidator : AbstractValidator<CurriculumGenerationRequest>
{
    public CurriculumGenerationRequestValidator()
    {
        RuleFor(x => x.PolicyHash).NotEmpty().MaximumLength(128);
        RuleFor(x => x.FailureSignature).NotEmpty().MaximumLength(128);
        RuleFor(x => x.StabilityMargin).InclusiveBetween(0f, 1f);
    }
}

public sealed class BcDemoUploadRequestValidator : AbstractValidator<BcDemoUploadRequest>
{
    public BcDemoUploadRequestValidator()
    {
        RuleFor(x => x.SkillName).NotEmpty().MaximumLength(64);
        RuleFor(x => x.FrameCount).InclusiveBetween(2, 50_000);
        RuleFor(x => x.JointCount).InclusiveBetween(1, 32);
        RuleFor(x => x.DurationMs).GreaterThan(0);
        RuleFor(x => x.DemoHash).NotEmpty().MaximumLength(128);
    }
}

public sealed class SceneCriticRequestValidator : AbstractValidator<SceneCriticRequest>
{
    public SceneCriticRequestValidator()
    {
        RuleFor(x => x.ImagePerceptualHash).NotEmpty().MaximumLength(128);
        RuleFor(x => x.SceneName).NotEmpty().MaximumLength(64);
    }
}

public sealed class DiagnosticsCopilotRequestValidator : AbstractValidator<DiagnosticsCopilotRequest>
{
    public DiagnosticsCopilotRequestValidator()
    {
        RuleFor(x => x.Question).NotEmpty().MaximumLength(512);
    }
}

public sealed class RewardAdvisorRequestValidator : AbstractValidator<RewardAdvisorRequest>
{
    public RewardAdvisorRequestValidator()
    {
        RuleFor(x => x.PolicyId).NotEmpty().MaximumLength(128);
        RuleFor(x => x.GuardFailureCodes).NotNull();
    }
}

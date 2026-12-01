using FluentValidation;
using PoRobotTrain.Shared.Contracts;

namespace PoRobotTrain.Api.Features.Ai;

/// <summary>
/// Minimal API endpoints exposing the async Part B AI enhancements under <c>/api/ai/*</c>.
/// </summary>
public static class AiEndpoints
{
    public static IEndpointRouteBuilder MapAiEndpoints(this IEndpointRouteBuilder app)
    {
        var group = app.MapGroup("/api/ai").WithTags("AI Enhancements");

        group.MapPost("/banter", async (
            BanterRequest req,
            IValidator<BanterRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.GenerateBanterAsync(req, ct));
        });

        group.MapPost("/curriculum", async (
            CurriculumGenerationRequest req,
            IValidator<CurriculumGenerationRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.GenerateCurriculumAsync(req, ct));
        });

        group.MapPost("/bc/demos", async (
            BcDemoUploadRequest req,
            IValidator<BcDemoUploadRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.RegisterBcDemoAsync(req, ct));
        });

        group.MapPost("/scene-critic", async (
            SceneCriticRequest req,
            IValidator<SceneCriticRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.EvaluateSceneAsync(req, ct));
        });

        group.MapPost("/copilot", async (
            DiagnosticsCopilotRequest req,
            IValidator<DiagnosticsCopilotRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.QueryCopilotAsync(req, ct));
        });

        group.MapPost("/reward-advisor", async (
            RewardAdvisorRequest req,
            IValidator<RewardAdvisorRequest> validator,
            AiEnhancementService service,
            CancellationToken ct) =>
        {
            var check = await validator.ValidateAsync(req, ct);
            if (!check.IsValid)
            {
                return Results.ValidationProblem(check.ToDictionary());
            }

            return Results.Ok(await service.AdviseRewardsAsync(req, ct));
        });

        return app;
    }
}

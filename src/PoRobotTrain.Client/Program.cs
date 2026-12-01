using Microsoft.AspNetCore.Components.Web;
using Microsoft.AspNetCore.Components.WebAssembly.Hosting;
using PoRobotTrain.Client;
using PoRobotTrain.Client.Services;
using FluentValidation;
using PoRobotTrain.Shared.Ai;
using PoRobotTrain.Shared.Validation;
using PoRobotTrain.Shared.Contracts;
using Radzen;

var builder = WebAssemblyHostBuilder.CreateDefault(args);
builder.RootComponents.Add<App>("#app");
builder.RootComponents.Add<HeadOutlet>("head::after");

builder.Services.AddScoped(_ => new HttpClient
{
    BaseAddress = new Uri(builder.HostEnvironment.BaseAddress)
});

builder.Services.AddRadzenComponents();
builder.Services.AddScoped<RobotApiClient>();
builder.Services.AddScoped<ConsoleApiClient>();
builder.Services.AddScoped<AiServicesClient>();
builder.Services.AddScoped<UiState>();
builder.Services.AddScoped<TwinKinematicsService>();

// Part A deterministic AI services (<2 ms frame budget, pure C#).
builder.Services.AddSingleton<UtilitySkillArbiter>();
builder.Services.AddSingleton<GoapKickPlanner>();
builder.Services.AddSingleton<MctsDisturbanceScheduler>();
builder.Services.AddSingleton<SpatialInfluenceMap>();
builder.Services.AddSingleton<TypedBlackboard>();
builder.Services.AddSingleton<MarkovCommandPredictor>();
builder.Services.AddSingleton<DwaVelocityFilter>();
builder.Services.AddSingleton<KinematicCapsuleLookahead>();
builder.Services.AddSingleton<ThermalHysteresisArbiter>();
builder.Services.AddSingleton<ContextSteeringSolver>();

// Validators by type, not by assembly scan: the trimmed Release build keeps exactly these constructors.
builder.Services.AddScoped<IValidator<MotionClipDto>, MotionClipValidator>();
builder.Services.AddScoped<IValidator<ConnectionProfileDto>, ConnectionProfileValidator>();
builder.Services.AddScoped<IValidator<WalkStartRequest>, WalkStartRequestValidator>();
builder.Services.AddScoped<IValidator<WalkThrowRequest>, WalkThrowRequestValidator>();
builder.Services.AddScoped<IValidator<WalkReplayRequest>, WalkReplayRequestValidator>();
builder.Services.AddScoped<IValidator<WalkFilterRequest>, WalkFilterRequestValidator>();
builder.Services.AddScoped<IValidator<TaughtPoseRequest>, TaughtPoseRequestValidator>();
builder.Services.AddScoped<IValidator<GapRequest>, GapRequestValidator>();
builder.Services.AddScoped<IValidator<DuelRequest>, DuelRequestValidator>();
builder.Services.AddScoped<IValidator<VerifySkillRequest>, VerifySkillRequestValidator>();
builder.Services.AddScoped<IValidator<RejectSkillRequest>, RejectSkillRequestValidator>();
builder.Services.AddScoped<IValidator<BanterRequest>, BanterRequestValidator>();
builder.Services.AddScoped<IValidator<CurriculumGenerationRequest>, CurriculumGenerationRequestValidator>();
builder.Services.AddScoped<IValidator<BcDemoUploadRequest>, BcDemoUploadRequestValidator>();
builder.Services.AddScoped<IValidator<SceneCriticRequest>, SceneCriticRequestValidator>();
builder.Services.AddScoped<IValidator<DiagnosticsCopilotRequest>, DiagnosticsCopilotRequestValidator>();
builder.Services.AddScoped<IValidator<RewardAdvisorRequest>, RewardAdvisorRequestValidator>();

await builder.Build().RunAsync();

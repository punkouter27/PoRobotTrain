using FluentValidation;
using Microsoft.Extensions.Options;
using PoRobotTrain.Api.Features.Auth;
using PoRobotTrain.Api.Features.Diagnostics;
using PoRobotTrain.Api.Features.RobotControl;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;
using Scalar.AspNetCore;
using Serilog;

Log.Logger = new LoggerConfiguration()
    .WriteTo.Console(formatProvider: System.Globalization.CultureInfo.InvariantCulture)
    .CreateBootstrapLogger();

try
{
    var builder = WebApplication.CreateBuilder(args);

    if (builder.Environment.IsEnvironment("Test"))
    {
        builder.WebHost.UseStaticWebAssets();
    }

    builder.Host.UseSerilog((ctx, services, cfg) => cfg
        .ReadFrom.Configuration(ctx.Configuration)
        .ReadFrom.Services(services)
        .Enrich.FromLogContext()
        .WriteTo.Console(formatProvider: System.Globalization.CultureInfo.InvariantCulture));

    builder.Services.AddProblemDetails();
    builder.Services.AddOpenApi(options =>
        options.OpenApiVersion = Microsoft.OpenApi.OpenApiSpecVersion.OpenApi3_1);

    builder.Services.Configure<RobotServiceOptions>(
        builder.Configuration.GetSection(RobotServiceOptions.SectionName));

    builder.Services.AddHttpClient<IRobotControlClient, RobotControlHttpClient>((sp, client) =>
    {
        var opts = sp.GetRequiredService<IOptions<RobotServiceOptions>>().Value;
        client.BaseAddress = new Uri(opts.BaseUrl);
        client.Timeout = RobotServiceTimeoutHandler.Ceiling; // per request: 5 s, longer for the skill tools (handler below)
        client.DefaultRequestHeaders.ConnectionClose = true; // Python BaseHTTPRequestHandler closes HTTP/1.0 sockets per response
    }).AddHttpMessageHandler(() => new RobotServiceTimeoutHandler());

    builder.AddEntraAuthentication();

    // One cached behaviour-service probe shared by /health and /api/diag (Features/Diagnostics/ServiceHealthReport.cs).
    builder.Services.AddSingleton(TimeProvider.System);
    builder.Services.AddSingleton<ServiceHealthReport>();
    builder.Services.AddHealthChecks()
        .AddCheck<BehaviourServiceHealthCheck>("behaviour-service")
        .AddCheck<EntraAuthHealthCheck>("entra-auth");

    // Request validators, registered by type (no assembly scan; same rules as the Client and the service).
    builder.Services.AddScoped<IValidator<VerifySkillRequest>, VerifySkillRequestValidator>();
    builder.Services.AddScoped<IValidator<RejectSkillRequest>, RejectSkillRequestValidator>();

    var app = builder.Build();

    app.UseExceptionHandler(new ExceptionHandlerOptions
    {
        StatusCodeSelector = ex => ex is BadHttpRequestException bad
            ? bad.StatusCode
            : StatusCodes.Status500InternalServerError
    });

    if (app.Environment.IsDevelopment() || app.Environment.IsEnvironment("Test"))
    {
        app.MapOpenApi().AllowAnonymous();
        app.MapScalarApiReference("/scalar").AllowAnonymous();
    }

    app.Use(async (ctx, next) =>
    {
        ctx.Response.Headers["X-Content-Type-Options"] = "nosniff";
        ctx.Response.Headers["X-Frame-Options"] = "DENY";
        ctx.Response.Headers["Referrer-Policy"] = "strict-origin-when-cross-origin";

        if (ctx.Request.Path.StartsWithSegments("/api/robot"))
        {
            var remote = ctx.Connection.RemoteIpAddress;
            if (remote is not null && !System.Net.IPAddress.IsLoopback(remote))
            {
                ctx.Response.StatusCode = StatusCodes.Status403Forbidden;
                return;
            }
        }

        if (ctx.Request.Path.StartsWithSegments("/_framework") || ctx.Request.Path.StartsWithSegments("/css") || ctx.Request.Path == "/")
        {
            ctx.Response.Headers.CacheControl = "no-cache, must-revalidate";
        }
        await next();
    });

    app.UseBlazorFrameworkFiles();
    // Browser twin assets (wwwroot/twin/, built by scripts/build_web_twin.py) use types the default provider lacks.
    var contentTypes = new Microsoft.AspNetCore.StaticFiles.FileExtensionContentTypeProvider();
    contentTypes.Mappings[".glb"] = "model/gltf-binary";
    contentTypes.Mappings[".onnx"] = "application/octet-stream";
    app.UseStaticFiles(new StaticFileOptions { ContentTypeProvider = contentTypes });
    app.UseRouting();
    app.UseAuthentication();
    app.UseAuthorization();

    app.MapAuthEndpoints();
    app.MapDiagEndpoints();
    app.MapRobotEndpoints();

    app.MapStaticAssets().AllowAnonymous();
    app.MapFallbackToFile("index.html").AllowAnonymous();

    app.Run();
}
catch (Exception ex) when (ex is not HostAbortedException)
{
    Log.Fatal(ex, "PoRobotTrain.Api failed to start");
    throw;
}
finally
{
    Log.CloseAndFlush();
}

public partial class Program;

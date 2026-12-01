using System.Text.Json;
using PoRobotTrain.Shared.Contracts;
using PoRobotTrain.Shared.Validation;
using Xunit;

namespace PoRobotTrain.Unit;

public sealed class FormValidatorTests
{
    private static readonly JsonSerializerOptions WebJson = new(JsonSerializerDefaults.Web);

    private static readonly List<KeyframeDto> OneKeyframe = [new KeyframeDto(0, new Dictionary<string, double> { ["head_yaw_joint"] = 0 })];

    [Fact]
    public void MotionNameFollowsTheServiceRule()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (string name, bool valid)[] cases =
        [
            ("wave_hello", true),
            ("a", true),
            ("Bad Name", false),
            ("_lead", false),
            ("", false),
            ("x23456789012345678901234567890123456789012", false),
        ];
        foreach (var (name, valid) in cases)
        {
            try
            {
                var result = new MotionClipValidator().Validate(new MotionClipDto(name, OneKeyframe));
                Assert.Equal(valid, result.IsValid);
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({name}, {valid}): {e.Message}");
            }
        }
    }

    [Fact]
    public void MotionNeedsAKeyframe()
    {
        var result = new MotionClipValidator().Validate(new MotionClipDto("ok", []));
        Assert.Contains(result.Errors, e => e.PropertyName == "Keyframes");
    }

    [Fact]
    public void ConnectionProfileFollowsTheServiceRule()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (string name, string target, string host, int port, bool valid)[] cases =
        [
            ("lab", "real", "192.168.123.164", 22, true),
            ("lab", "real", "bad host!", 22, false),
            ("lab", "real", "10.0.0.2", 70000, false),
            ("lab", "moon", "10.0.0.2", 22, false),
            ("", "sim", "127.0.0.1", 8765, false),
        ];
        foreach (var (name, target, host, port, valid) in cases)
        {
            try
            {
                var result = new ConnectionProfileValidator().Validate(new ConnectionProfileDto(name, target, host, port));
                Assert.Equal(valid, result.IsValid);
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({name}, {target}, {host}, {port}, {valid}): {e.Message}");
            }
        }
    }

    [Fact]
    public void DiagSnapshotWrittenByTheApiReadsBackInTheClient()
    {
        // the API serialises with ASP.NET web defaults (camelCase); the client reads with RobotJsonContext
        var dto = new DiagSnapshotDto("PoRobotTrain", "261122", "Production", "http://127.0.0.1:8765", true, "snapshot", 26);
        var json = JsonSerializer.Serialize(dto, WebJson);
        Assert.Equal(dto, JsonSerializer.Deserialize(json, RobotJsonContext.Default.DiagSnapshotDto));
    }
}

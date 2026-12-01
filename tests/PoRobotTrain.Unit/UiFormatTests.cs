using PoRobotTrain.Client.Services;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>UI audit 2026-11-30: readings show their age in words, and the training device in one word.</summary>
public sealed class UiFormatTests
{
    [Fact]
    public void AgeIsInWords()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (double seconds, string expected)[] cases =
        [
            (0.5, "live"),
            (40, "40 s ago"),
            (169, "2 min ago"),
            (3600, "1 h ago"),
            (4762, "1 h 19 min ago"),
            (3 * 86400 + 5, "3 d ago"),
        ];
        foreach (var (seconds, expected) in cases)
        {
            try
            {
                Assert.Equal(expected, UiFormat.Age(seconds));
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({seconds}, {expected}): {e.Message}");
            }
        }
    }

    [Fact]
    public void DeviceIsOneWord()
    {
        // table-driven (one test per rule keeps Unit under its cap as cases grow)
        (string? device, string expected)[] cases =
        [
            (null, ""),
            ("cuda", "cuda"),
            ("cpu", "cpu"),
            ("NVIDIA GeForce RTX 5070 Ti Laptop GPU / Intel64 Family 6 Model 198 Stepping 2, GenuineIntel", "GPU"),
            ("Intel64 Family 6 Model 198 Stepping 2, GenuineIntel", "CPU"),
        ];
        foreach (var (device, expected) in cases)
        {
            try
            {
                Assert.Equal(expected, UiFormat.ShortDevice(device));
            }
            catch (Xunit.Sdk.XunitException e)
            {
                throw new Xunit.Sdk.XunitException($"case ({device}, {expected}): {e.Message}");
            }
        }
    }
}

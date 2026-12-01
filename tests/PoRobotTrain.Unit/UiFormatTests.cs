using PoRobotTrain.Client.Services;
using Xunit;

namespace PoRobotTrain.Unit;

/// <summary>UI audit 2026-11-30: readings show their age in words, and the training device in one word.</summary>
public sealed class UiFormatTests
{
    [Theory]
    [InlineData(0.5, "live")]
    [InlineData(40, "40 s ago")]
    [InlineData(169, "2 min ago")]
    [InlineData(3600, "1 h ago")]
    [InlineData(4762, "1 h 19 min ago")]
    [InlineData(3 * 86400 + 5, "3 d ago")]
    public void AgeIsInWords(double seconds, string expected) => Assert.Equal(expected, UiFormat.Age(seconds));

    [Theory]
    [InlineData(null, "")]
    [InlineData("cuda", "cuda")]
    [InlineData("cpu", "cpu")]
    [InlineData("NVIDIA GeForce RTX 5070 Ti Laptop GPU / Intel64 Family 6 Model 198 Stepping 2, GenuineIntel", "GPU")]
    [InlineData("Intel64 Family 6 Model 198 Stepping 2, GenuineIntel", "CPU")]
    public void DeviceIsOneWord(string? device, string expected) => Assert.Equal(expected, UiFormat.ShortDevice(device));
}

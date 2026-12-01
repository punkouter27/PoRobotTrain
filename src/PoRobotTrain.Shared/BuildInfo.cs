using System.Reflection;

namespace PoRobotTrain.Shared;

public static class BuildInfo
{
    public static string GetVersion(Assembly assembly) =>
        assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
            .FirstOrDefault(a => a.Key == "BuildVersion")?.Value ?? "dev";
}

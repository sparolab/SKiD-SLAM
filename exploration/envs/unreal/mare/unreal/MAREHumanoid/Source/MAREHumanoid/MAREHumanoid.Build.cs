using UnrealBuildTool;

public class MAREHumanoid : ModuleRules
{
	public MAREHumanoid(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "URLab" });
		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"Sockets", "Networking", "URLabEditor", "UnrealLidarCam", "UnrealSimClock", "ImageWrapper", "RenderCore"
		});
	}
}

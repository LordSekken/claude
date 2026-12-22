using UnrealBuildTool;

// Editor-only helpers for the level build scripts (Python cannot reach every material enum).
public class DriftGameEditor : ModuleRules
{
	public DriftGameEditor(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "UnrealEd", "MaterialEditor" });
	}
}

using UnrealBuildTool;
public class HadoRiverPilot006 : ModuleRules {
 public HadoRiverPilot006(ReadOnlyTargetRules Target) : base(Target) {
 PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
 PublicDependencyModuleNames.AddRange(new string[] {"Core", "CoreUObject", "Engine", "InputCore", "Landscape", "Water", "Foliage", "Json", "JsonUtilities", "RenderCore", "RHI"});
 if (Target.bBuildEditor) PrivateDependencyModuleNames.AddRange(new string[] {"UnrealEd", "LandscapeEditor", "MeshDescription"});
 }
}

using UnrealBuildTool;
public class HadoRiverPilot006Target : TargetRules {
 public HadoRiverPilot006Target(TargetInfo Target) : base(Target) {
 Type = TargetType.Game; DefaultBuildSettings = BuildSettingsVersion.V2; IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_2; ExtraModuleNames.Add("HadoRiverPilot006");
 }
}

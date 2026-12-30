using UnrealBuildTool;
public class HadoRiverPilot006EditorTarget : TargetRules {
 public HadoRiverPilot006EditorTarget(TargetInfo Target) : base(Target) {
 Type = TargetType.Editor; DefaultBuildSettings = BuildSettingsVersion.V2; IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_2; ExtraModuleNames.Add("HadoRiverPilot006");
 }
}

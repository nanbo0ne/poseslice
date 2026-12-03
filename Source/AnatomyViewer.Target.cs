using UnrealBuildTool;

public class AnatomyViewerTarget : TargetRules
{
    public AnatomyViewerTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("AnatomyViewer");
    }
}

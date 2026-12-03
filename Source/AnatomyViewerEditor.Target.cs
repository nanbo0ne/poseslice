using UnrealBuildTool;

public class AnatomyViewerEditorTarget : TargetRules
{
    public AnatomyViewerEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("AnatomyViewer");
    }
}

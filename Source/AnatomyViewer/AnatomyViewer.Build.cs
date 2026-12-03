using UnrealBuildTool;
using System.IO;

public class AnatomyViewer : ModuleRules
{
    public AnatomyViewer(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        CppStandard = CppStandardVersion.Cpp20;
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore" });
        PrivateDependencyModuleNames.AddRange(new[] {
            "Json", "XmlParser", "Slate", "SlateCore", "RHI", "RenderCore", "ProceduralMeshComponent", "ApplicationCore"
        });
        if (Target.Platform == UnrealTargetPlatform.Win64)
        {
            PublicSystemLibraries.Add("ole32.lib");
        }
        RuntimeDependencies.Add("$(TargetOutputDir)/ufbx.LICENSE",
            Path.Combine(ModuleDirectory, "Private", "ThirdParty", "ufbx.LICENSE"), StagedFileType.NonUFS);
    }
}

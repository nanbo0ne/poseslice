#include "AnatomyRuntime.h"

#include "Components/SceneComponent.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "UnrealClient.h"

namespace
{
struct FView
{
    const TCHAR* Name;
    double Yaw;
    double Pitch;
    double Range;
    double Height;
    bool bSkinOnly = false;
    bool bSingleLightA = false;
    bool bPressure = true;
    bool bPoseMode = false;
    bool bInternal = false;
    bool bHipSection = false;
    bool bPuppet = false;
};

constexpr FView PressureViews[]{
    {TEXT("01-studio-left-pressure-on.png"), -135., -12., 112., 82.},
    {TEXT("02-studio-left-pressure-off.png"), -135., -12., 112., 82., false, false, false},
    {TEXT("03-single-light-a-left-pressure-on.png"), -128.04, -26.67, 92.90, 94.59, false, true},
    {TEXT("04-single-light-a-right-pressure-on.png"), -51.96, -26.67, 92.90, 94.59, false, true},
    {TEXT("05-single-light-a-front-pressure-on.png"), -90., -26.67, 92.90, 94.59, false, true},
    {TEXT("06-single-light-a-left-pressure-off.png"), -128.04, -26.67, 92.90, 94.59, false, true, false},
    {TEXT("07-single-light-a-right-pressure-off.png"), -51.96, -26.67, 92.90, 94.59, false, true, false},
    {TEXT("08-single-light-a-front-pressure-off.png"), -90., -26.67, 92.90, 94.59, false, true, false}
};

constexpr FView PoseOverlayViews[]{
    {TEXT("01-pose-skeleton-on.png"), -105., -6., 218., 96., false, false, true, true},
    {TEXT("02-pose-skeleton-off.png"), -105., -6., 218., 96.}
};

constexpr FView NeckViews[]{
    {TEXT("01-side.png"), 0., -2., 54., 158., true},
    {TEXT("02-front-oblique.png"), -48., -3., 58., 158., true},
    {TEXT("03-rear-oblique.png"), 120., -3., 58., 158., true},
    {TEXT("04-single-light.png"), -24., -3., 82., 156., false, true}
};

constexpr FView HipFlexionViews[]{
    {TEXT("01-studio-side.png"), 0., -5., 114., 81.},
    {TEXT("02-reference-side.png"), 22.38, -10.14, 172.77, 94.70, false, true},
    {TEXT("03-forward-oblique.png"), -12., -10.14, 172.77, 94.70, false, true},
    {TEXT("04-rear-oblique.png"), 44., -10.14, 172.77, 94.70, false, true},
    {TEXT("05-anterior-hip-close.png"), 7.1, -5.4, 69., 94.7, false, true},
    {TEXT("06-front-oblique-hip.png"), -64., -8., 144., 88., false, true},
    {TEXT("09-anterior-hip-skin.png"), 7.1, -5.4, 69., 94.7, true, true},
    {TEXT("07-front-oblique-tissues.png"), -64., -8., 144., 88., false, true, true, false, true},
    {TEXT("08-sagittal-hip-section.png"), 2., -3., 125., 89., false, true, true, false, false, true}
};

constexpr FView PuppetViews[]{
    {TEXT("01-anatomy-side.png"), 0., -5., 160., 91.},
    {TEXT("02-puppet-side.png"), 0., -5., 160., 91., false, false, true, false, false, false, true},
    {TEXT("03-puppet-oblique.png"), -62., -9., 174., 94., false, false, true, false, false, false, true},
    {TEXT("04-anatomy-oblique.png"), -62., -9., 174., 94.},
    {TEXT("05-puppet-before-cut.png"), 2., -3., 125., 89., false, true, true, false, false, false, true},
    {TEXT("06-anatomy-cut.png"), 2., -3., 125., 89., false, true, true, false, false, true, true}
};

struct FDisplacement
{
    int32 Count = 0;
    int32 AbovePointOneMillimeter = 0;
    double Maximum = 0.;
    double SumSquared = 0.;

    void Add(double Millimeters)
    {
        ++Count;
        AbovePointOneMillimeter += Millimeters > .1;
        Maximum = FMath::Max(Maximum, Millimeters);
        SumSquared += FMath::Square(Millimeters);
    }

    TSharedRef<FJsonObject> ToJson() const
    {
        auto Result = MakeShared<FJsonObject>();
        Result->SetNumberField(TEXT("vertices"), Count);
        Result->SetNumberField(TEXT("vertices_above_0_1_mm"), AbovePointOneMillimeter);
        Result->SetNumberField(TEXT("max_mm"), Maximum);
        Result->SetNumberField(TEXT("rms_mm"), Count ? FMath::Sqrt(SumSquared / Count) : 0.);
        return Result;
    }
};

bool MeasurePressureChange(const FAnatomyPoseFrame& WithPressure, const FAnatomyPoseFrame& WithoutPressure,
    int32 SkinPart, const FCutPartData& RestSkin, FJsonObject& Result)
{
    if (WithPressure.Bones.Num() != WithoutPressure.Bones.Num()) return false;
    for (int32 Index = 0; Index < WithPressure.Bones.Num(); ++Index)
    {
        const auto& A = WithPressure.Bones[Index];
        const auto& B = WithoutPressure.Bones[Index];
        if (!A.Head.Equals(B.Head, 1.e-6f) || !A.Rotation.Equals(B.Rotation, 1.e-6f)) return false;
    }
    if (!WithPressure.Parts.IsValidIndex(SkinPart) || !WithoutPressure.Parts.IsValidIndex(SkinPart)) return false;
    const auto& A = WithPressure.Parts[SkinPart].Surface.Positions;
    const auto& B = WithoutPressure.Parts[SkinPart].Surface.Positions;
    if (A.IsEmpty() || A.Num() != B.Num() || A.Num() != static_cast<int32>(RestSkin.Exterior.mesh.vertices.size())) return false;

    FDisplacement All, HipBand, AnteriorSideHip;
    for (int32 Index = 0; Index < A.Num(); ++Index)
    {
        const double Delta = FVector3f::Distance(A[Index], B[Index]) * 1000.;
        if (!FMath::IsFinite(Delta)) return false;
        All.Add(Delta);
        const auto& Rest = RestSkin.Exterior.mesh.vertices[Index].position;
        const double Side = FMath::Abs(Rest.x);
        if (Rest.z >= .80 && Rest.z <= 1.10 && Side <= .245) HipBand.Add(Delta);
        if (Rest.z >= .925 && Rest.z <= 1.075 && Side >= .075 && Side <= .205 && Rest.y < .05)
            AnteriorSideHip.Add(Delta);
    }
    Result.SetBoolField(TEXT("bone_transforms_match"), true);
    Result.SetObjectField(TEXT("skin"), All.ToJson());
    Result.SetObjectField(TEXT("hip_band"), HipBand.ToJson());
    Result.SetObjectField(TEXT("anterior_side_hip"), AnteriorSideHip.ToJson());
    return HipBand.Count > 0 && AnteriorSideHip.Count > 0;
}

constexpr FView Views[]{
    {TEXT("01-front-full.png"), -90., 0., 209., 115.},
    {TEXT("02-front-hips.png"), -90., -3., 108., 82.},
    {TEXT("03-left-hips.png"), -135., -12., 112., 82.},
    {TEXT("04-right-hips.png"), -45., -12., 112., 82.},
    {TEXT("05-side.png"), 0., -5., 114., 81.},
    {TEXT("06-back-feet.png"), 90., -9., 104., 77.},
    {TEXT("07-front-feet.png"), -90., -8., 85., 55.},
    {TEXT("08-left-hips-skin-only.png"), -135., -12., 112., 82., true},
    {TEXT("09-front-feet-skin-only.png"), -90., -8., 85., 55., true},
    // Match the reference viewport using the visible pelvis, spine, and hip markers.
    {TEXT("10-single-light-a-left-hips.png"), -128.04, -26.67, 92.90, 94.59, false, true},
    {TEXT("11-single-light-a-right-hips.png"), -51.96, -26.67, 92.90, 94.59, false, true},
    {TEXT("12-single-light-a-front-hips.png"), -90., -26.67, 92.90, 94.59, false, true},
    {TEXT("13-single-light-a-left-hips-skin-only.png"), -128.04, -26.67, 92.90, 94.59, true, true},
    {TEXT("14-single-light-a-far-left-hips.png"), -145., -26.67, 92.90, 94.59, false, true},
    {TEXT("15-single-light-a-far-right-hips.png"), -35., -26.67, 92.90, 94.59, false, true}
};

struct FViewQa
{
    FString Dir, Pep, Requested;
    TMap<FString, bool> InitialLayerVisibility;
    TSharedPtr<const FAnatomyPoseFrame, ESPMode::ThreadSafe> PressureReference;
    TSharedPtr<FJsonObject> PressureMeasurements;
    FTransform PressureBodyTransform = FTransform::Identity;
    int32 SingleLightA = INDEX_NONE;
    int32 Frame = 0;
    double LastPhase = 0.;
    bool bStarted = false;
    bool bPlacedCamera = false;
    bool bSkinOnly = false;
    bool bSingleLightA = false;
    bool bFinished = false;
    bool bComparePressure = false;
    bool bComparePoseOverlay = false;
    bool bHipFlexionViews = false;
    bool bInternal = false;
    bool bInitialPressure = true;
    bool bComparePuppet = false;
    double RigidError = 0.;

    FViewQa()
    {
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPoseViewDir="), Dir);
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPosePep="), Pep);
        bComparePressure = FParse::Param(FCommandLine::Get(), TEXT("AnatomyPosePressureCompare"));
        bComparePoseOverlay = !bComparePressure && FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseOverlayCompare"));
        bHipFlexionViews = !bComparePressure && !bComparePoseOverlay &&
            FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseHipFlexionViews"));
        bComparePuppet = FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseCompatibilityViews"));
        if (bComparePressure) PressureMeasurements = MakeShared<FJsonObject>();
        if (Dir.IsEmpty() || FPaths::IsRelative(Dir)) bFinished = true;
    }

    TConstArrayView<FView> ActiveViews() const
    {
        if (FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseNeckViews"))) return MakeArrayView(NeckViews);
        if (bComparePressure) return MakeArrayView(PressureViews);
        if (bComparePuppet) return MakeArrayView(PuppetViews);
        if (bComparePoseOverlay) return MakeArrayView(PoseOverlayViews);
        if (bHipFlexionViews) return MakeArrayView(HipFlexionViews);
        return MakeArrayView(Views);
    }

    bool WritePressureMeasurements() const
    {
        if (!bComparePressure) return true;
        if (!PressureMeasurements->HasField(TEXT("studio")) || !PressureMeasurements->HasField(TEXT("gallery"))) return false;
        FString Json;
        return FJsonSerializer::Serialize(PressureMeasurements.ToSharedRef(), TJsonWriterFactory<>::Create(&Json)) &&
            FFileHelper::SaveStringToFile(Json, *(Dir / TEXT("pressure-compare.json")),
                FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    }

    void Finish(const FString& Error = {})
    {
        bFinished = true;
        FFileHelper::SaveStringToFile(Error.IsEmpty() ? FString(TEXT("PASS")) : Error,
            *(Dir / TEXT("result.txt")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    }
};
}

void FAnatomyViewerRuntime::TickPoseViewQa()
{
    static FViewQa Qa;
    if (Qa.bFinished || !Camera || !BodyRoot || !Pose.Rig) return;
    const double Now = FPlatformTime::Seconds();
    if (!Qa.bStarted)
    {
        if (!IFileManager::Get().MakeDirectory(*Qa.Dir, true)) { Qa.bFinished = true; return; }
        if (Qa.Pep.IsEmpty() || !FPaths::FileExists(Qa.Pep)) { Qa.Finish(TEXT("PEP fixture missing.")); return; }
        const int32 Studio = Data.Scenes.IndexOfByPredicate([](const FAnatomyScene& Scene) { return Scene.Id == TEXT("studio"); });
        if (Studio == INDEX_NONE) { Qa.Finish(TEXT("Neutral studio missing.")); return; }
        Qa.SingleLightA = Data.Scenes.IndexOfByPredicate([](const FAnatomyScene& Scene) { return Scene.Id == TEXT("gallery"); });
        if (Qa.SingleLightA == INDEX_NONE) { Qa.Finish(TEXT("Single Light A scene missing.")); return; }
        Qa.InitialLayerVisibility = LayerVisibility;
        if (Qa.bComparePressure) Qa.bInitialPressure = Pose.bSoftTissuePressure;
        SetQuality(1, false, false);
        SetSkinEdgeTransmission(false);
        SetSectionMode(EAnatomySectionMode::Off);
        SwitchScene(Studio);
        ImportPoseFile(Qa.Pep);
        Qa.LastPhase = Now;
        Qa.bStarted = true;
        return;
    }
    if (Now - Qa.LastPhase > 25.)
    {
        Qa.Finish(Qa.Requested.IsEmpty() ? FString(TEXT("Timed out applying pose.")) :
            FString(TEXT("Timed out capturing viewport ")) + FPaths::GetCleanFilename(Qa.Requested));
        return;
    }
    if (FParse::Param(FCommandLine::Get(), TEXT("AnatomyVerifyStaticFbx")))
    {
        if (!Pose.bImporting)
            Qa.Finish(Pose.Message.Contains(TEXT("FBX 无可播放动画")) ? FString() : Pose.Message);
        return;
    }
    if (Pose.bImporting || IsPoseChanging() || !Pose.Displayed) return;
    if (!Pose.Clips.IsValidIndex(Pose.ClipIndex) || !Pose.Clips[Pose.ClipIndex].bIsPep)
    {
        Qa.Finish(FString(TEXT("PEP import failed. ")) + Pose.Message);
        return;
    }
    const TConstArrayView<FView> ActiveViews = Qa.ActiveViews();
    if (!Qa.Requested.IsEmpty())
    {
        if (FScreenshotRequest::IsScreenshotRequested() || IFileManager::Get().FileSize(*Qa.Requested) <= 0) return;
        Qa.Requested.Reset();
        Qa.bPlacedCamera = false;
        Qa.LastPhase = Now;
        if (++Qa.Frame == ActiveViews.Num())
        {
            const bool bWritten = Qa.WritePressureMeasurements();
            if (Qa.bComparePressure)
            {
                SetSoftTissuePressure(Qa.bInitialPressure);
                Qa.PressureReference.Reset();
            }
            if (Qa.bComparePuppet)
            {
                const FString Result = FString::Printf(TEXT("{\"same_pose_and_time\":true,\"cut_returned_to_anatomy\":true,\"rigid_max_relative_error\":%.10g}"),
                    Qa.RigidError);
                if (!FFileHelper::SaveStringToFile(Result, *(Qa.Dir / TEXT("puppet-check.json"))))
                {
                    Qa.Finish(TEXT("Could not save puppet measurements."));
                    return;
                }
            }
            Qa.Finish(bWritten ? FString() : FString(TEXT("Could not save pressure measurements.")));
        }
        return;
    }
    const auto& View = ActiveViews[Qa.Frame];
    if (!Qa.bPlacedCamera)
    {
        if (Pose.bMode != View.bPoseMode) TogglePoseMode();
        if (View.bSingleLightA && !Qa.bSingleLightA)
        {
            SwitchScene(Qa.SingleLightA);
            Qa.bSingleLightA = true;
            Qa.PressureReference.Reset();
        }
        if (Qa.bComparePressure && Pose.bSoftTissuePressure != View.bPressure) SetSoftTissuePressure(View.bPressure);
        const auto BeforeModeSwitch = Pose.Displayed;
        const double TimeBeforeModeSwitch = Pose.DisplayedTime;
        if (Qa.bComparePuppet && !(View.bHipSection && bPuppetMode)) SetPuppetMode(View.bPuppet);
        if (View.bSkinOnly != Qa.bSkinOnly || View.bInternal != Qa.bInternal || View.bHipSection)
        {
            for (const auto& Layer : Data.Layers)
            {
                const bool bShallow = Layer.Id == TEXT("skin") || Layer.Id == TEXT("approx_fat");
                const bool bHipTissue = Layer.Id == TEXT("bone") || Layer.Id == TEXT("muscle") ||
                    Layer.Id == TEXT("arteries") || Layer.Id == TEXT("veins") || Layer.Id == TEXT("nerves") ||
                    Layer.Id == TEXT("digestive") || Layer.Id == TEXT("urinary") || Layer.Id == TEXT("reproductive");
                const bool bVisible = View.bInternal ? bHipTissue : View.bHipSection ? (bShallow || bHipTissue) :
                    View.bSkinOnly ? Layer.Id == TEXT("skin") : Qa.InitialLayerVisibility.FindRef(Layer.Id);
                if (LayerVisibility.FindRef(Layer.Id) != bVisible) SetLayer(Layer.Id, bVisible);
            }
            Qa.bSkinOnly = View.bSkinOnly;
            Qa.bInternal = View.bInternal;
        }
        if (View.bHipSection)
        {
            SetCutGuideVisible(false);
            SetSectionMode(EAnatomySectionMode::Cut);
            ChangePlane({-1., 0., 0.}, .095, true);
        }
        if (Qa.bComparePuppet)
        {
            Qa.RigidError = FMath::Max(Qa.RigidError, Puppet.RigidTriangleError());
            if (BeforeModeSwitch != Pose.Displayed || !FMath::IsNearlyEqual(TimeBeforeModeSwitch, Pose.DisplayedTime) ||
                (View.bPuppet && !View.bHipSection) != bPuppetMode || Qa.RigidError > .001)
            {
                Qa.Finish(TEXT("Puppet display changed the shared pose or violated rigid geometry."));
                return;
            }
            if (Qa.Frame == 1 && FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseExportPuppetMesh")) &&
                !Puppet.SaveQaMesh(Qa.Dir / TEXT("puppet.obj")))
            {
                Qa.Finish(TEXT("Could not save posed shell geometry."));
                return;
            }
        }
        Yaw = View.Yaw;
        Pitch = View.Pitch;
        Range = View.Range;
        LookAt = BodyRoot->GetComponentTransform().TransformPosition(FVector(0., 0., View.Height));
        UpdateCamera();
        Qa.bPlacedCamera = true;
        Qa.LastPhase = Now;
        return;
    }
    if (Now - Qa.LastPhase < .55 || FScreenshotRequest::IsScreenshotRequested()) return;
    if (View.bHipSection && (bCutRunning || LastSettled != Revision)) return;
    if (Qa.bComparePressure)
    {
        const TCHAR* Scene = View.bSingleLightA ? TEXT("gallery") : TEXT("studio");
        if (View.bPressure)
        {
            Qa.PressureReference = Pose.Displayed;
            Qa.PressureBodyTransform = BodyRoot->GetComponentTransform();
        }
        else if (!Qa.PressureMeasurements->HasField(Scene))
        {
            const int32 SkinPart = Pose.Rig->SkinPart;
            auto Measurements = MakeShared<FJsonObject>();
            if (!Qa.PressureReference || !BodyRoot->GetComponentTransform().Equals(Qa.PressureBodyTransform) ||
                !CutData || !CutData->IsValidIndex(SkinPart) ||
                !MeasurePressureChange(*Qa.PressureReference, *Pose.Displayed, SkinPart, (*CutData)[SkinPart], *Measurements))
            {
                Qa.Finish(TEXT("Pressure frames do not have matching pose or skin geometry."));
                return;
            }
            Qa.PressureMeasurements->SetObjectField(Scene, Measurements);
            Qa.PressureReference.Reset();
        }
    }
    Qa.Requested = Qa.Dir / View.Name;
    if (FPaths::FileExists(Qa.Requested)) { Qa.Finish(TEXT("Screenshot destination already exists.")); return; }
    const bool bShowUI = Qa.bComparePoseOverlay || FParse::Param(FCommandLine::Get(), TEXT("AnatomyVerifyBuildStamp"));
    FScreenshotRequest::RequestScreenshot(Qa.Requested, bShowUI, false, false, FIntRect(), true);
    Qa.LastPhase = Now;
}

#include "Misc/ConfigCacheIni.h"
#include "AnatomyRuntime.h"

#include "AnatomyGapFill.h"
#include "AnatomyDiscGeometry.h"
#include "AnatomyRender.h"
#include "AnatomyViewerMode.h"
#include "Async/Async.h"
#include "Components/SceneComponent.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"

namespace
{
// Unreal coordinates use centimeters. This shifts only the illustrative cap, into its own retained side.
constexpr double ApproxFillInset = .035;
// The two widest soft-tissue bevels rise by a combined 0.76 mm.
constexpr double MinRoundedSplitGap = .08;

enum class EGapInput : uint8 { Ignore, Skin, Soft, Bone, Organ, Sensitive, Vessel };

struct FGapOpening
{
    anatomy_cut::SectionResult Section;
    anatomy_cut::GapTissue Tissue;
};

anatomy_cut::GapTissue GapTissueFor(EGapInput Input)
{
    switch (Input)
    {
    case EGapInput::Bone: return anatomy_cut::GapTissue::Bone;
    case EGapInput::Organ: return anatomy_cut::GapTissue::Organ;
    case EGapInput::Sensitive: return anatomy_cut::GapTissue::Sensitive;
    case EGapInput::Vessel: return anatomy_cut::GapTissue::Vessel;
    default: return anatomy_cut::GapTissue::Soft;
    }
}

EGapInput GapInputFor(const FAnatomyPart& Part)
{
    if (Part.Kind == TEXT("skin")) return EGapInput::Skin;
    if (Part.Layer == TEXT("bone")) return EGapInput::Bone;
    if (Part.Id == TEXT("Female_Respiratory_Diaphragm")) return EGapInput::Soft;
    if (Part.Layer == TEXT("lungs") || Part.Layer == TEXT("cerebrum") || Part.Layer == TEXT("brain_alt") ||
        Part.Layer == TEXT("brain") || Part.Layer == TEXT("eyes")) return EGapInput::Sensitive;
    if (Part.Layer == TEXT("heart") || Part.Layer == TEXT("digestive") || Part.Layer == TEXT("urinary") ||
        Part.Layer == TEXT("reproductive")) return EGapInput::Organ;
    if (Part.Layer == TEXT("arteries") || Part.Layer == TEXT("veins") || Part.Layer == TEXT("lymph") ||
        Part.Layer == TEXT("nerves")) return EGapInput::Vessel;
    return EGapInput::Soft;
}

double CapInset(const FBodyPartComponent& Draw, const FString& Layer, int32 PartIndex)
{
    if (Draw.bApproxMarrow) return -ApproxFillInset;
    if (Draw.bApproxFill) return ApproxFillInset;
    // Show real gland lobules above the overlapping breast-fat enclosure.
    if (Layer == TEXT("breast_gland")) return -.015;
    if (Layer == TEXT("muscle"))
    {
        // Separate coincident caps by a stable display priority without changing their contours.
        const uint32 Priority = (static_cast<uint32>(PartIndex) * 103u) % 251u;
        return .003 + .017 * double(Priority) / 250.;
    }
    return 0.;
}

bool IsApproxFillKind(const FString& Kind)
{
    return Kind == TEXT("fill") || Kind == TEXT("marrow");
}

FVector AsVector(const anatomy_cut::Vec3& Value)
{
    return FVector(Value.x, Value.y, Value.z);
}

bool IntersectsBounds(const FBox3d& Bounds, const anatomy_cut::Plane& Plane)
{
    const FVector Normal = AsVector(Plane.normal);
    const double Center = FVector::DotProduct(Bounds.GetCenter(), Normal);
    const double Radius = FVector::DotProduct(Bounds.GetExtent(), Normal.GetAbs());
    return Center - Radius <= Plane.offset && Center + Radius >= Plane.offset;
}

FVector2D MeshProjectionRange(const TArray<FCutPartData>& Parts, anatomy_cut::Vec3 Normal)
{
    const anatomy_cut::Plane Projection{Normal, 0.};
    double Low = TNumericLimits<double>::Max();
    double High = -TNumericLimits<double>::Max();
    for (const auto& Part : Parts)
    {
        if (IsApproxFillKind(Part.Kind)) continue;
        const auto& Mesh = Part.Exterior;
        if (Mesh.tree.empty()) continue;
        const auto Visit = [&](auto&& Self, std::uint32_t NodeIndex) -> void
        {
            const auto& Node = Mesh.tree[NodeIndex];
            const auto [MinProjection, MaxProjection] = Node.bounds.Distances(Projection);
            if (MinProjection >= Low && MaxProjection <= High) return;
            if (Node.left != anatomy_cut::detail::missing)
            {
                Self(Self, Node.left);
                Self(Self, Node.right);
                return;
            }
            for (std::uint32_t Triangle = Node.begin; Triangle < Node.end; ++Triangle)
            {
                for (const auto Vertex : Mesh.mesh.triangles[Mesh.order[Triangle]].indices)
                {
                    const auto Point = Mesh.mesh.vertices[Vertex].position;
                    const double ProjectionValue = Point.x * Normal.x + Point.y * Normal.y + Point.z * Normal.z;
                    Low = FMath::Min(Low, ProjectionValue);
                    High = FMath::Max(High, ProjectionValue);
                }
            }
        };
        Visit(Visit, 0);
    }
    return Low <= High ? FVector2D(Low - .0015, High + .0015) : FVector2D(-.05, 1.87);
}

anatomy_cut::SectionResult BuildSide(const FCutPartData& Part, anatomy_cut::Plane Plane,
    bool bPhysical, bool bCaptureOpenBounds = false, bool bCaptureContour = false, bool bRoundCap = false)
{
    anatomy_cut::SectionOptions Options;
    const bool bFill = IsApproxFillKind(Part.Kind);
    const bool bHeartWithWall = Part.Layer == TEXT("heart") && Part.Volume;
    Options.include_surface = bPhysical && !bFill && (!Part.Volume || bHeartWithWall);
    Options.align_fiber = Part.bMuscle;
    Options.capture_open_bounds = bCaptureOpenBounds;
    Options.capture_contours = bCaptureContour;
    Options.cap_disjoint_from_open = Part.Layer == TEXT("digestive");
    if (Part.Kind == TEXT("skin") && !Part.Volume) Options.skin_thickness = .0018;
    // Widths are in meters. Keep mineralized bone and its marrow presentation coplanar.
    if (bRoundCap && Part.Kind != TEXT("sheet") && Part.Layer != TEXT("bone") && Part.Kind != TEXT("marrow"))
    {
        if (Part.Kind == TEXT("skin"))
        {
            Options.cap_edge_width = .00095;
            Options.cap_edge_degrees = 14.;
        }
        else if (Part.bMuscle || Part.Kind == TEXT("fill") || Part.Layer == TEXT("breast_fat"))
        {
            Options.cap_edge_width = .0036;
            Options.cap_edge_degrees = 8.;
        }
        else
        {
            Options.cap_edge_width = .0024;
            Options.cap_edge_degrees = 6.;
        }
    }
    auto Result = anatomy_cut::ComputeSection(Part.Volume && !bHeartWithWall ? *Part.Volume : Part.Exterior, Plane, Options);
    if (bHeartWithWall && Result.cap.triangles.empty())
    {
        // Where the original model already describes the open chambers, keep
        // its own section. Use the added myocardial wall for uncapped slices.
        Options.include_surface = false;
        auto Wall = anatomy_cut::ComputeSection(*Part.Volume, Plane, Options);
        if (!Wall.cap.triangles.empty())
        {
            Wall.surface = MoveTemp(Result.surface);
            Result = MoveTemp(Wall);
        }
    }
    else if (!bHeartWithWall && Part.Volume && bPhysical && !bFill)
    {
        Options.include_surface = true;
        Options.skin_thickness = 0.;
        Options.capture_open_bounds = false;
        Options.capture_contours = bCaptureContour;
        Options.cap_edge_width = 0.;
        auto Exterior = anatomy_cut::ComputeSection(Part.Exterior, Plane, Options);
        Result.surface = MoveTemp(Exterior.surface);
        Result.contours = MoveTemp(Exterior.contours);
    }
    if (Part.Kind == TEXT("sheet"))
    {
        Result.cap = {};
        Result.open_components = 0;
    }
    return Result;
}

anatomy_cut::Mesh BuildBackingAtDepth(const TArray<FCutPartData>& Parts, const TArray<EGapInput>& Inputs,
    int32 SkinIndex, const TArray<FGapOpening>& Openings, anatomy_cut::Plane Retained)
{
    const auto Recessed = anatomy_cut::RecessedGapPlane(Retained);
    if (!IntersectsBounds(Parts[SkinIndex].Bounds, Recessed)) return {};
    const auto Skin = anatomy_cut::ComputeSection(Parts[SkinIndex].Exterior, Recessed);
    if (Skin.cap.triangles.empty()) return {};

    TArray<anatomy_cut::SectionResult> Sections;
    Sections.Reserve(Parts.Num());
    std::vector<anatomy_cut::GapObstacle> Obstacles;
    Obstacles.reserve(Parts.Num() + Openings.Num());
    for (int32 Index = 0; Index < Parts.Num(); ++Index)
    {
        const EGapInput Role = Inputs[Index];
        if (Role == EGapInput::Ignore || Role == EGapInput::Skin || !IntersectsBounds(Parts[Index].Bounds, Recessed)) continue;
        const bool bPreserveCavity = Role != EGapInput::Soft;
        auto& Section = Sections[Sections.Add(BuildSide(Parts[Index], Recessed, false, bPreserveCavity, bPreserveCavity))];
        Obstacles.push_back({Section, bPreserveCavity, false, GapTissueFor(Role)});
    }
    // Retain the sightline through a curved lumen from its opening down to the sampled tissue.
    for (const auto& Opening : Openings) Obstacles.push_back({Opening.Section, true, true, Opening.Tissue});
    return anatomy_cut::BuildGapBacking(Recessed, Skin.cap, Obstacles, false);
}

FSectionWork CutParts(const TArray<FCutPartData>& Parts, const TArray<int32>& Visible,
    const TArray<EGapInput>& GapInputs, anatomy_cut::Plane Plane, int64 Revision, bool bPhysical, bool bSplit, bool bRoundCap)
{
    FSectionWork Work;
    Work.Revision = Revision;
    Work.bPhysical = bPhysical;
    Work.bSplit = bSplit;
    const anatomy_cut::Plane Opposite{{-Plane.normal.x, -Plane.normal.y, -Plane.normal.z}, -Plane.offset};
    for (const int32 Index : Visible)
    {
        const auto& Part = Parts[Index];
        if (!IntersectsBounds(Part.Bounds, Plane)) continue;
        if (Part.Kind == TEXT("sheet") && !bPhysical) continue;
        auto Near = BuildSide(Part, Plane, bPhysical, false, false, bRoundCap);
        auto Far = bSplit ? BuildSide(Part, Opposite, bPhysical, false, false, bRoundCap) : anatomy_cut::SectionResult{};
        Work.Pieces.Add({Index, MoveTemp(Near), MoveTemp(Far)});
    }
    if (GapInputs.IsEmpty()) return Work;

    const int32 SkinIndex = GapInputs.IndexOfByKey(EGapInput::Skin);
    if (SkinIndex == INDEX_NONE) return Work;
    TArray<FGapOpening> Openings;
    for (int32 Index = 0; Index < Parts.Num(); ++Index)
    {
        const EGapInput Role = GapInputs[Index];
        if (Role == EGapInput::Ignore || Role == EGapInput::Skin || Role == EGapInput::Soft ||
            !IntersectsBounds(Parts[Index].Bounds, Plane)) continue;
        Openings.Add({BuildSide(Parts[Index], Plane, false, true, true), GapTissueFor(Role)});
    }
    Work.Gap = BuildBackingAtDepth(Parts, GapInputs, SkinIndex, Openings, Plane);
    if (bSplit) Work.PositiveGap = BuildBackingAtDepth(Parts, GapInputs, SkinIndex, Openings, Opposite);
    return Work;
}

void SetClip(const TArray<UMaterialInstanceDynamic*>& Materials, FLinearColor Normal, float Offset, bool bEnabled)
{
    for (auto* Material : Materials)
    {
        Material->SetVectorParameterValue(TEXT("ClipNormal"), Normal);
        Material->SetScalarParameterValue(TEXT("ClipOffset"), Offset);
        Material->SetScalarParameterValue(TEXT("ClipEnabled"), bEnabled ? 1.f : 0.f);
    }
}

void HideMesh(UProceduralMeshComponent* Component, bool bReleaseGeometry = false)
{
    if (!Component) return;
    Component->SetVisibility(false);
    if (bReleaseGeometry && Component->GetNumSections() > 0) Component->ClearAllMeshSections();
}

void UploadIfPresent(UProceduralMeshComponent*& Component, USceneComponent& BodyRoot,
    const anatomy_cut::Mesh& Mesh, const TArray<UMaterialInstanceDynamic*>& Materials, FVector Shift, bool bVisible)
{
    if (Mesh.triangles.empty()) { HideMesh(Component, true); return; }
    if (!Component) Component = AddAnatomyMesh(BodyRoot);
    Component->SetRelativeLocation(Shift);
    UploadAnatomyMesh(*Component, Mesh, Materials);
    Component->SetVisibility(bVisible);
}
}

#include "AnatomyDiscSection.inl"

void FAnatomyViewerRuntime::StartCut(bool bPhysical)
{
    TArray<int32> Visible;
    TArray<EGapInput> GapInputs;
    if (bPhysical && bShowApproxFill && LayerVisibility.FindRef(TEXT("skin")))
        GapInputs.Init(EGapInput::Ignore, Data.Parts.Num());
    for (int32 Index = 0; Index < Data.Parts.Num(); ++Index)
    {
        const auto& Part = Data.Parts[Index];
        if (BodyParts[Index].bApproxFill ? IsApproxFillVisible(BodyParts[Index]) : LayerVisibility.FindRef(Part.Layer))
            Visible.Add(Index);
        if (GapInputs.IsEmpty() || BodyParts[Index].bApproxFill || Part.Kind == TEXT("sheet")) continue;
        GapInputs[Index] = GapInputFor(Part);
    }
    const TWeakObjectPtr<AAnatomyViewerController> Weak(&Owner);
    const auto Rest = CutData;
    const auto Posed = Pose.Displayed && !Pose.DisplayedInput.bNeutral ? Pose.Displayed : nullptr;
    const auto CachedPose = Posed && Pose.CutPoseRevision == Posed->Revision ? Pose.CutRepository : nullptr;
    const int64 Version = Revision;
    const auto FrozenPlane = Plane;
    const auto FrozenDiscs = Discs;
    const auto Rig = Pose.Rig;
    const bool bFinite = NeedsFiniteSection(), bSmooth = bSmoothSection;
    const bool bSplit = SectionMode == EAnatomySectionMode::Split;
    const bool bRoundCap = bPhysical && !bSmoothSection && (!bSplit || SplitGap >= MinRoundedSplitGap);
    LastRequest = FPlatformTime::Seconds();
    bCutRunning = true;
    LastPreview = Version;
    if (bPhysical) LastSettled = Version;
    Async(EAsyncExecution::ThreadPool, [Weak, Rest, Posed, CachedPose, Visible = MoveTemp(Visible),
        GapInputs = MoveTemp(GapInputs), FrozenDiscs, Rig, bFinite, bSmooth, FrozenPlane, Version, bPhysical, bSplit, bRoundCap]()
    {
        const double Start = FPlatformTime::Seconds();
        auto Repository = CachedPose ? CachedPose : Rest;
        if (Posed && !CachedPose) Repository = MakePosedAnatomyRepository(*Rest, *Posed);
        FSectionWork Work = bFinite ? CutDiscs(*Repository, Visible, GapInputs, FrozenDiscs, Rig.Get(), Version, bPhysical, bSmooth) : CutParts(*Repository, Visible, GapInputs, FrozenPlane, Version, bPhysical, bSplit, bRoundCap);
        if (Posed)
        {
            Work.PoseRevision = Posed->Revision;
            Work.PoseRepository = Repository;
        }
        Work.CutMs = (FPlatformTime::Seconds() - Start) * 1000.;
        AsyncTask(ENamedThreads::GameThread, [Weak, Work = MoveTemp(Work)]() mutable
        {
            if (auto* Controller = Weak.Get())
            {
                if (auto* Runtime = Controller->GetViewer()) Runtime->CompleteCut(MoveTemp(Work));
            }
        });
    });
}

void FAnatomyViewerRuntime::CompleteCut(FSectionWork&& Work)
{
    bCutRunning = false;
    if (Work.PoseRepository && Pose.Displayed && Pose.Displayed->Revision == Work.PoseRevision)
    {
        Pose.CutPoseRevision = Work.PoseRevision;
        Pose.CutRepository = MoveTemp(Work.PoseRepository);
    }
    if (Work.Revision != Revision || !HasActiveDiscs()) return;
    bFiniteDisplayed = Work.bFinite;
    DiscFeedback = MoveTemp(Work.Feedback);
    RecordPoseQaCut(Work);
    if (Work.bPhysical && Work.PoseRevision >= 0)
    {
        Pose.CutMs = Work.CutMs;
        UE_LOG(LogTemp, Display, TEXT("ANATOMY_POSE_CUT revision=%lld ms=%.1f"),
            static_cast<long long>(Work.PoseRevision), Work.CutMs);
    }
    int32 WithOpenContours = 0;
    const FVector SplitDirection = ToUnrealVector(Plane.normal);
    const FVector SplitShift = SplitDirection * SplitGap;
    const bool bShowCaps = !Work.bSplit || SplitGap > .01;
    if (Work.bFinite)
    {
        for (auto& D : BodyParts)
        {
            HideMesh(D.Exterior); HideMesh(D.Cap); HideMesh(D.Clipped); HideMesh(D.SplitCap);
            HideMesh(D.SplitPhysical); HideMesh(D.SplitPreview);
            for(auto* M : D.Surfaces) M->SetScalarParameterValue(TEXT("ClipEnabled"), 0.f);
        }
        HideMesh(SplitGapCap);
    }
    for (auto& Piece : Work.Pieces)
    {
        auto& Draw = BodyParts[Piece.Part];
        const auto& Material = Data.Parts[Piece.Part];
        if (!Draw.bApproxFill && (Piece.Mesh.open_components > 0 || Piece.Mesh.invalid_domains > 0 ||
            Piece.Positive.open_components > 0 || Piece.Positive.invalid_domains > 0)) ++WithOpenContours;
        if ((Work.bPhysical || Work.bFinite) && !Draw.bApproxFill)
        {
            const bool bHasSurface = !Piece.Mesh.surface.triangles.empty();
            if (bHasSurface) UploadAnatomyMesh(*Draw.Clipped, Piece.Mesh.surface, Draw.Surfaces);
            Draw.Clipped->SetVisibility(bHasSurface);
            Draw.Exterior->SetVisibility(false);
            if (Work.bSplit)
            {
                // The completed halves already have physically cropped triangles. The preview mask is only for dragging.
                for (auto* Surface : Draw.Surfaces) Surface->SetScalarParameterValue(TEXT("ClipEnabled"), 0.f);
                UploadIfPresent(Draw.SplitPhysical, *BodyRoot, Piece.Positive.surface, Draw.Surfaces, SplitShift, true);
                HideMesh(Draw.SplitPreview);
            }
        }
        Draw.CapMaterial->SetScalarParameterValue(TEXT("Roughness"), Draw.bApproxFill || Material.Layer == TEXT("bone") ? .74f : .61f);
        const FVector Inset = (Work.bFinite ? FVector::ZeroVector : SplitDirection) * CapInset(Draw, Material.Layer, Piece.Part);
        UploadIfPresent(Draw.Cap, *BodyRoot, Piece.Mesh.cap, {Draw.CapMaterial}, -Inset, bShowCaps);
        if (Work.bSplit)
        {
            UploadIfPresent(Draw.SplitCap, *BodyRoot, Piece.Positive.cap, {Draw.CapMaterial}, SplitShift + Inset, bShowCaps);
            if (Draw.bApproxFill && Draw.SplitCap) Draw.SplitCap->SetCastShadow(false);
            Draw.bSplitCapsReady = true;
        }
    }
    if (Work.bPhysical)
    {
        bGapCapsReady = !Work.Gap.triangles.empty() || !Work.PositiveGap.triangles.empty();
        if (bGapCapsReady && GapMaterials.IsEmpty())
        {
            auto* Template = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_SectionCap.M_SectionCap"));
            if (!Template) Template = UMaterial::GetDefaultMaterial(MD_Surface);
            const FLinearColor Colors[]{
                FLinearColor(.55f, .397f, .186f), // Adipose tissue
                FLinearColor(.43f, .294f, .248f), // Intermuscular fascia
                FLinearColor(.43f, .299f, .216f), // Loose connective and peri-organ tissue
            };
            for (const auto& Color : Colors)
            {
                auto* Material = UMaterialInstanceDynamic::Create(Template, BodyRoot);
                Material->SetVectorParameterValue(TEXT("Tint"), Color);
                Material->SetScalarParameterValue(TEXT("Roughness"), .82f);
                Material->SetScalarParameterValue(TEXT("ReliefStrength"), .035f);
                Material->SetScalarParameterValue(TEXT("SmoothSection"), bSmoothSection ? 1.f : 0.f);
                Material->SetScalarParameterValue(TEXT("InspectionUnlit"), UsesUnlitMaterials() ? 1.f : 0.f);
                GapMaterials.Add(Material);
            }
        }
        UploadIfPresent(GapCap, *BodyRoot, Work.Gap, GapMaterials, FVector::ZeroVector, bShowCaps);
        UploadIfPresent(SplitGapCap, *BodyRoot, Work.PositiveGap, GapMaterials, SplitShift, bShowCaps);
        for (auto* Component : {GapCap, SplitGapCap})
        {
            if (!Component) continue;
            Component->SetCastShadow(false);
            // Retain every shared material on the component even when this cut uses only one kind of tissue.
            for (int32 Slot = 0; Slot < GapMaterials.Num(); ++Slot) Component->SetMaterial(Slot, GapMaterials[Slot]);
        }
    }
    if (DiscFeedback.IsValidIndex(SelectedDisc) && DiscFeedback[SelectedDisc].Candidates.Num() > 1)
        Status = TEXT("请点选高亮截面");
    else if (DiscFeedback.IsValidIndex(SelectedDisc) && DiscFeedback[SelectedDisc].bPartial)
        Status = TEXT("扩大圆盘以完成分离");
    else Status = WithOpenContours > 0 ? FString::Printf(TEXT("%d 个相交部位含开放轮廓，细节待校正"), WithOpenContours) : FString();
}

void FAnatomyViewerRuntime::ChangePlane(anatomy_cut::Vec3 Direction, double Offset, bool bOn, bool bFromPose)
{
    if (!BodyRoot) return;
    if (bOn && bPuppetMode) SetPuppetMode(false);
    const FVector Normal = AsVector(Direction).GetSafeNormal();
    auto& selected = Discs[SelectedDisc];
    if (!CutGuideAnchor().Equals(selected.Pivot,1.e-5) ||
        !Normal.Equals(AsVector(selected.Plane.normal),1.e-6) ||
        !FMath::IsNearlyEqual(Offset,selected.Plane.offset,1.e-5)) selected.Choice = INDEX_NONE;
    if (Normal.IsNearlyZero()) return;
    if (!bHasCutRange || !Normal.Equals(AsVector(Plane.normal), 1e-8))
    {
        CachedCutRange = Pose.Displayed ? PoseCutRange(Normal) : MeshProjectionRange(*CutData, {Normal.X, Normal.Y, Normal.Z});
        bHasCutRange = true;
    }
    Plane = {{Normal.X, Normal.Y, Normal.Z}, Offset};
    if (CutAttachment && !bFromPose) SaveCutAttachment();
    bEnabled = bOn;
    if (!bOn) SectionMode = EAnatomySectionMode::Off;
    else if (SectionMode == EAnatomySectionMode::Off) SectionMode = EAnatomySectionMode::Cut;
    SaveSelectedDisc();
    ++Revision;
    LastEdit = FPlatformTime::Seconds();
    Status.Reset();
    if (bOn)
    {
        Status = IsPoseChanging() ? TEXT("姿势预览，暂停后更新切面") :
            SectionMode == EAnatomySectionMode::Split ? TEXT("正在计算两侧切面") : TEXT("正在计算切面");
    }
    UpdateClip();
}

void FAnatomyViewerRuntime::UpdateClip()
{
    if (!BodyRoot) return;
    UpdatePuppet();
    const FTransform Transform = BodyRoot->GetComponentTransform();
    const FVector Normal = Transform.TransformVectorNoScale(ToUnrealVector(Plane.normal));
    const auto Tint = FLinearColor(Normal.X, Normal.Y, Normal.Z, 0.);
    const auto ReverseTint = FLinearColor(-Normal.X, -Normal.Y, -Normal.Z, 0.);
    const float Offset = FVector::DotProduct(Normal, Transform.GetLocation()) + 100.0 * Plane.offset;
    const FVector LocalNormal = AsVector(Plane.normal);
    const FVector SplitShift = ToUnrealVector(Plane.normal) * SplitGap;
    const bool finite = NeedsFiniteSection();
    const bool bSplit = !finite && SectionMode == EAnatomySectionMode::Split;
    const bool bReleaseGap = !bEnabled || !bShowApproxFill || !LayerVisibility.FindRef(TEXT("skin"));
    if (finite && bFiniteDisplayed && !IsPoseChanging())
    {
        for (int32 i=0;i<BodyParts.Num();++i)
        {
            auto& D=BodyParts[i];
            if (D.bApproxFill ? !IsApproxFillVisible(D) : !LayerVisibility.FindRef(Data.Parts[i].Layer))
            { HideMesh(D.Clipped); HideMesh(D.Cap); }
        }
        if(!bShowApproxFill || !LayerVisibility.FindRef(TEXT("skin")))HideMesh(GapCap);
        return;
    }
    bFiniteDisplayed = false;
    HideMesh(GapCap, bReleaseGap);
    HideMesh(SplitGapCap, bReleaseGap || !bSplit);
    bGapCapsReady = false;
    for (int32 Index = 0; Index < BodyParts.Num(); ++Index)
    {
        auto& Draw = BodyParts[Index];
        Draw.bSplitCapsReady = false;
        if (Draw.bApproxFill)
        {
            const bool bRelease = !bEnabled || !IsApproxFillVisible(Draw);
            HideMesh(Draw.Cap, bRelease);
            HideMesh(Draw.SplitCap, bRelease || !bSplit);
            continue;
        }
        const auto& Part = Data.Parts[Index];
        const auto& DataPart = (*CutData)[Index];
        const FBox3d& Bounds = PartBounds(Index);
        const double Center = FVector::DotProduct(Bounds.GetCenter(), LocalNormal);
        const double Radius = FVector::DotProduct(Bounds.GetExtent(), LocalNormal.GetAbs());
        const bool bPuppetDetail = Part.Layer == TEXT("eyes") || Part.Layer.StartsWith(TEXT("hair_"));
        const bool bLayerVisible = LayerVisibility.FindRef(Part.Layer) && (!bPuppetMode || bPuppetDetail);
        if (bLayerVisible) UpdatePoseExterior(Index);
        const bool bPositive = Center - Radius > Plane.offset;
        const bool bCrossing = !bPositive && Center + Radius >= Plane.offset;
        Draw.bMoveExterior = bSplit && bPositive;
        Draw.Exterior->SetRelativeLocation(Draw.bMoveExterior ? SplitShift : FVector::ZeroVector);
        const bool bPoseAvailable = !Pose.Displayed || !Pose.Displayed->Parts[Index].Surface.Positions.IsEmpty();
        Draw.Exterior->SetVisibility(bLayerVisible && bPoseAvailable && (finite || !bEnabled || bSplit || !bPositive));
        HideMesh(Draw.Clipped);
        HideMesh(Draw.Cap);
        const bool bDualPreview = bSplit && bLayerVisible && bPoseAvailable && bCrossing;
        HideMesh(Draw.SplitPhysical, !bDualPreview);
        HideMesh(Draw.SplitCap, !bDualPreview);
        SetClip(Draw.Surfaces, Tint, Offset, !finite && bEnabled && bCrossing);
        if (!bDualPreview)
        {
            HideMesh(Draw.SplitPreview, true);
            continue;
        }
        if (!Draw.SplitPreview)
        {
            Draw.SplitPreview = AddAnatomyMesh(*BodyRoot);
            for (const auto& Material : Part.Materials)
            {
                auto* Instance = CreateMaterial(Material, Draw.SplitPreview, false, Part.Kind == TEXT("skin"));
                const int32 Slot = Draw.SplitPreviewMaterials.Add(Instance);
                Draw.SplitPreview->SetMaterial(Slot, Instance);
            }
        }
        if (Draw.SplitPreview->GetNumSections() == 0)
        {
            UploadAnatomyMesh(*Draw.SplitPreview, DataPart.Exterior.mesh, Draw.SplitPreviewMaterials, &Draw.SplitPreviewTopology);
            Draw.SplitPreviewPoseRevision = -1;
        }
        UpdatePoseSplitPreview(Index);
        Draw.SplitPreview->SetRelativeLocation(SplitShift);
        SetClip(Draw.SplitPreviewMaterials, ReverseTint, -Offset - SplitGap, true);
        Draw.SplitPreview->SetVisibility(true);
    }
}

void FAnatomyViewerRuntime::SetSectionMode(EAnatomySectionMode Mode)
{
    if (Mode != EAnatomySectionMode::Off && bPuppetMode) SetPuppetMode(false);
    if (!BodyRoot || SectionMode == Mode) return;
    SectionMode = Mode;

    ChangePlane(Plane.normal, Plane.offset, Mode != EAnatomySectionMode::Off);
}

void FAnatomyViewerRuntime::SetSplitGap(float Amount)
{
    if (!BodyRoot || SectionMode != EAnatomySectionMode::Split) return;
    const bool bWasWideEnough = SplitGap >= MinRoundedSplitGap;
    SplitGap = FMath::Clamp(double(Amount), 0., 1.) * MaxSplitGap;
    SaveSelectedDisc();
    if (NeedsFiniteSection()) { ChangePlane(Plane.normal, Plane.offset, bEnabled, true); return; }
    if (!bSmoothSection && bWasWideEnough != (SplitGap >= MinRoundedSplitGap))
    {
        ChangePlane(Plane.normal, Plane.offset, true, true);
        return;
    }
    const FVector Direction = ToUnrealVector(Plane.normal);
    const FVector Shift = Direction * SplitGap;
    const FTransform Transform = BodyRoot->GetComponentTransform();
    const FVector Normal = Transform.TransformVectorNoScale(ToUnrealVector(Plane.normal));
    const float ReverseOffset = -FVector::DotProduct(Normal, Transform.GetLocation()) - 100. * Plane.offset - SplitGap;
    if (bGapCapsReady)
    {
        if (GapCap) GapCap->SetVisibility(SplitGap > .01 && GapCap->GetNumSections() > 0);
        if (SplitGapCap)
        {
            SplitGapCap->SetRelativeLocation(Shift);
            SplitGapCap->SetVisibility(SplitGap > .01 && SplitGapCap->GetNumSections() > 0);
        }
    }
    for (int32 Index = 0; Index < BodyParts.Num(); ++Index)
    {
        auto& Draw = BodyParts[Index];
        if (Draw.bMoveExterior) Draw.Exterior->SetRelativeLocation(Shift);
        for (auto* Component : {Draw.SplitPreview, Draw.SplitPhysical})
            if (Component) Component->SetRelativeLocation(Shift);
        if (Draw.SplitCap) Draw.SplitCap->SetRelativeLocation(Shift + Direction * CapInset(Draw, Data.Parts[Index].Layer, Index));
        for (auto* Material : Draw.SplitPreviewMaterials)
            Material->SetScalarParameterValue(TEXT("ClipOffset"), ReverseOffset);
        if (Draw.bSplitCapsReady)
        {
            Draw.Cap->SetVisibility(SplitGap > .01 && Draw.Cap->GetNumSections() > 0);
            if (Draw.SplitCap) Draw.SplitCap->SetVisibility(SplitGap > .01 && Draw.SplitCap->GetNumSections() > 0);
        }
    }
}

void FAnatomyViewerRuntime::SetApproxFill(bool bOn)
{
    if (!BodyRoot || bShowApproxFill == bOn) return;
    bShowApproxFill = bOn;
    GConfig->SetBool(TEXT("AnatomyViewer.Display"), TEXT("ApproxFill"), bOn, GGameUserSettingsIni);
    GConfig->Flush(false, GGameUserSettingsIni);
    ChangePlane(Plane.normal, Plane.offset, bEnabled);
}

bool FAnatomyViewerRuntime::IsApproxFillVisible(const FBodyPartComponent& Draw) const
{
    return Draw.bApproxMarrow
        ? LayerVisibility.FindRef(TEXT("bone")) && LayerVisibility.FindRef(TEXT("approx_marrow"))
        : bShowApproxFill && LayerVisibility.FindRef(TEXT("skin"));
}

void FAnatomyViewerRuntime::SetSectionSmooth(bool bOn)
{
    if (bSmoothSection == bOn) return;
    bSmoothSection = bOn;
    for (auto* Material : GapMaterials) Material->SetScalarParameterValue(TEXT("SmoothSection"), bOn ? 1.f : 0.f);
    for (auto& Draw : BodyParts)
        if (Draw.CapMaterial) Draw.CapMaterial->SetScalarParameterValue(TEXT("SmoothSection"), bOn ? 1.f : 0.f);
    if (bEnabled) ChangePlane(Plane.normal, Plane.offset, true);
}

FVector2D FAnatomyViewerRuntime::SectionRange() const
{
    return CachedCutRange;
}

void FAnatomyViewerRuntime::SetAxis(int32 Axis, bool bOn)
{
    CutAngles = FVector::ZeroVector;
    if (SelectedDisc == 0 && !bOn) CutPivot = FVector(0., 0., .91);
    bOn = bOn && (bEnabled || SelectedDisc == 0);
    if (Axis == 0) ChangePlane({1., 0., 0.}, CutPivot.X, bOn);
    else if (Axis == 1) ChangePlane({0., 1., 0.}, CutPivot.Y, bOn);
    else ChangePlane({0., 0., 1.}, CutPivot.Z, bOn);
}

void FAnatomyViewerRuntime::SetAngle(int32 Axis, float Degrees)
{
    if (!BodyRoot || Axis < 0 || Axis >= 3 || !FMath::IsFinite(Degrees)) return;
    const double Value = FMath::Clamp<double>(Degrees, -180., 180.);
    if (FMath::IsNearlyEqual(CutAngles[Axis], Value, 1e-5)) return;

    const auto Rotation = [](const FVector& Angles) {
        const FQuat X(FVector::ForwardVector, FMath::DegreesToRadians(Angles.X));
        const FQuat Y(FVector::RightVector, FMath::DegreesToRadians(Angles.Y));
        const FQuat Z(FVector::UpVector, FMath::DegreesToRadians(Angles.Z));
        return Z * Y * X;
    };
    const FVector CurrentNormal = AsVector(Plane.normal);
    const FVector BaseNormal = Rotation(CutAngles).UnrotateVector(CurrentNormal);
    CutAngles[Axis] = Value;
    const FVector Direction = Rotation(CutAngles).RotateVector(BaseNormal).GetSafeNormal();
    if (bEnabled && Direction.Equals(CurrentNormal, 1e-8)) return;

    // Keep one body-local point on the current plane when any angle changes.
    CutPivot += (Plane.offset - FVector::DotProduct(CutPivot, CurrentNormal)) * CurrentNormal;
    ChangePlane({Direction.X, Direction.Y, Direction.Z}, FVector::DotProduct(CutPivot, Direction), bEnabled);
}

float FAnatomyViewerRuntime::GetAngle(int32 Axis) const
{
    return static_cast<float>(CutAngles[Axis]);
}

void FAnatomyViewerRuntime::SetCutOffset(double Offset)
{
    if (bEnabled && FMath::IsNearlyEqual(Plane.offset, Offset, .0001)) return;
    const FVector Direction = AsVector(Plane.normal);
    CutPivot += (Offset - FVector::DotProduct(CutPivot, Direction)) * Direction;
    ChangePlane(Plane.normal, Offset, bEnabled);
}

int32 FAnatomyViewerRuntime::GetActiveAxis() const
{
    if (FMath::Abs(Plane.normal.x) >= 1. - 1e-7) return 0;
    if (FMath::Abs(Plane.normal.y) >= 1. - 1e-7) return 1;
    if (FMath::Abs(Plane.normal.z) >= 1. - 1e-7) return 2;
    return INDEX_NONE;
}

void FAnatomyViewerRuntime::SetLayer(const FString& Id, bool bOn)
{
    LayerVisibility.FindOrAdd(Id) = bOn;
    if (bOn)
    {
        const auto* Selected = Data.Layers.FindByPredicate([&Id](const auto& Layer) { return Layer.Id == Id; });
        if (Selected && !Selected->Exclusive.IsEmpty())
        {
            for (const auto& Layer : Data.Layers)
            {
                if (Layer.Id != Id && Layer.Exclusive == Selected->Exclusive) LayerVisibility.FindOrAdd(Layer.Id) = false;
            }
        }
    }
    ChangePlane(Plane.normal, Plane.offset, bEnabled);
}

void FAnatomyViewerRuntime::SaveSelectedDisc()
{
    auto& Disc = Discs[SelectedDisc];
    Disc.Plane = Plane;
    Disc.Pivot = CutGuideAnchor();
    Disc.Angles = CutAngles;
    Disc.Mode = SectionMode;
    Disc.GapCm = SplitGap;
    Disc.Attachment = CutAttachment;
}

bool FAnatomyViewerRuntime::HasActiveDiscs() const
{
    return Discs.ContainsByPredicate([](const auto& D) { return D.Mode != EAnatomySectionMode::Off; });
}

bool FAnatomyViewerRuntime::NeedsFiniteSection() const
{
    if (!HasActiveDiscs()) return false;
    // The single-plane preview reads Plane and SectionMode from the current selection.
    return SelectedDisc != 0 || Discs.ContainsByPredicate([](const auto& Disc) {
        return !Disc.bUnlimited && Disc.Mode != EAnatomySectionMode::Off;
    });
}

void FAnatomyViewerRuntime::SelectDisc(int32 Index)
{
    if (!Discs.IsValidIndex(Index)) return;
    GuideDrag.Reset();
    SelectedDisc = Index;
    const auto Disc = Discs[Index];
    CutPivot = Disc.Pivot;
    CutAngles = Disc.Angles;
    CutAttachment = Disc.Attachment;
    SectionMode = Disc.Mode;
    SplitGap = Disc.GapCm;
    ChangePlane(Disc.Plane.normal, Disc.Plane.offset, Disc.Mode != EAnatomySectionMode::Off, true);
}

void FAnatomyViewerRuntime::AddDisc()
{
    SaveSelectedDisc();
    FAnatomyDisc Disc = Discs[SelectedDisc];
    Disc.bUnlimited = false;
    Disc.RadiusCm = 10.;
    Disc.Mode = EAnatomySectionMode::Off;
    Disc.Choice = INDEX_NONE;
    Disc.Attachment.Reset();
    SelectDisc(Discs.Add(Disc));
    SetCutGuideVisible(true);
}

void FAnatomyViewerRuntime::RemoveDisc()
{
    if (SelectedDisc == 0) return;
    Discs.RemoveAt(SelectedDisc);
    DiscFeedback.Reset();
    SelectDisc(SelectedDisc - 1);
}

void FAnatomyViewerRuntime::SetDiscRadius(double Cm)
{
    if (Discs[SelectedDisc].bUnlimited) return;
    Discs[SelectedDisc].RadiusCm = FMath::Clamp(Cm, .5, 200.);
    Discs[SelectedDisc].Choice = INDEX_NONE;
    ChangePlane(Plane.normal, Plane.offset, bEnabled, true);
}

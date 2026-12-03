#include "AnatomyCutGuideVisuals.h"

#include "AnatomyRender.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Math/RotationMatrix.h"
#include "ProceduralMeshComponent.h"
#include "UObject/UObjectGlobals.h"

namespace
{
using FVisuals = FAnatomyCutGuideVisuals;
constexpr int32 RadialSegments = 24;
const FVector AxisDirections[] = {FVector(1., 0., 0.), FVector(0., -1., 0.), FVector(0., 0., 1.)};
const FLinearColor AxisColors[] = {
    FLinearColor(.93f, .12f, .095f), FLinearColor(.09f, .78f, .29f), FLinearColor(.13f, .42f, .98f)
};
constexpr float RingOpacity = .86f;

struct FGuideMesh
{
    TArray<FVector> Positions;
    TArray<FVector> Normals;
    TArray<int32> Indices;

    int32 AddVertex(FVector Position, FVector Normal)
    {
        Normals.Add(Normal);
        return Positions.Add(Position);
    }

    void AddTriangle(int32 A, int32 B, int32 C)
    {
        // Geometry is authored with an outward cross product, then wound for Unreal.
        Indices.Add(A);
        Indices.Add(C);
        Indices.Add(B);
    }

    void AddQuad(int32 A, int32 B, int32 C, int32 D)
    {
        AddTriangle(A, B, C);
        AddTriangle(A, C, D);
    }

    void Upload(UProceduralMeshComponent& Mesh, int32 Section) const
    {
        Mesh.CreateMeshSection_LinearColor(Section, Positions, Indices, Normals, {}, {}, {}, false, false);
    }
};

void UploadPlane(UProceduralMeshComponent& Mesh)
{
    constexpr int32 Sides = 64;
    FGuideMesh Face, Border;
    Face.AddVertex(FVector::ZeroVector, FVector::UpVector);
    for (int32 Index = 0; Index < Sides; ++Index)
    {
        const double A = UE_TWO_PI * Index / Sides;
        const FVector Radial(FMath::Cos(A), FMath::Sin(A), 0.);
        Face.AddVertex(Radial * .993, FVector::UpVector);
        Border.AddVertex(Radial, FVector::UpVector);
        Border.AddVertex(Radial * .993, FVector::UpVector);
        const int32 Next = (Index + 1) % Sides;
        Face.AddTriangle(0, Index + 1, Next + 1);
        Border.AddQuad(2 * Index, 2 * Next, 2 * Next + 1, 2 * Index + 1);
    }
    Face.Upload(Mesh, 0);
    Border.Upload(Mesh, 1);
    // The square marks the orientation of the unbounded plane and has no cut boundary.
    FGuideMesh Plane;
    Plane.AddVertex(FVector(-.5, -.5, 0.), FVector::UpVector);
    Plane.AddVertex(FVector( .5, -.5, 0.), FVector::UpVector);
    Plane.AddVertex(FVector( .5,  .5, 0.), FVector::UpVector);
    Plane.AddVertex(FVector(-.5,  .5, 0.), FVector::UpVector);
    Plane.AddQuad(0, 1, 2, 3);
    Plane.Upload(Mesh, 2);
}

void UploadArrow(UProceduralMeshComponent& Mesh, int32 Section, FVector Axis)
{
    FGuideMesh Arrow;
    const FVector Reference = FMath::Abs(Axis.Z) > .9 ? FVector::ForwardVector : FVector::UpVector;
    const FVector U = FVector::CrossProduct(Reference, Axis).GetSafeNormal();
    const FVector V = FVector::CrossProduct(Axis, U);
    const auto AddRing = [&](double Along, double Radius, double NormalRise)
    {
        const int32 First = Arrow.Positions.Num();
        for (int32 Segment = 0; Segment < RadialSegments; ++Segment)
        {
            const double Angle = 2. * UE_PI * double(Segment) / RadialSegments;
            const FVector Radial = U * FMath::Cos(Angle) + V * FMath::Sin(Angle);
            Arrow.AddVertex(Axis * Along + Radial * Radius, (Radial + Axis * NormalRise).GetSafeNormal());
        }
        return First;
    };
    const int32 Base = AddRing(FVisuals::ArrowStart, FVisuals::ArrowShaftRadius, 0.);
    const int32 Shoulder = AddRing(FVisuals::ArrowShoulder, FVisuals::ArrowShaftRadius, 0.);
    const int32 Head = AddRing(FVisuals::ArrowShoulder, FVisuals::ArrowHeadRadius,
        FVisuals::ArrowHeadRadius / (FVisuals::ArrowEnd - FVisuals::ArrowShoulder));
    const int32 BaseCenter = Arrow.AddVertex(Axis * FVisuals::ArrowStart, -Axis);
    const int32 Tip = Arrow.AddVertex(Axis * FVisuals::ArrowEnd, Axis);
    for (int32 Segment = 0; Segment < RadialSegments; ++Segment)
    {
        const int32 Next = (Segment + 1) % RadialSegments;
        Arrow.AddTriangle(BaseCenter, Base + Next, Base + Segment);
        Arrow.AddQuad(Base + Segment, Base + Next, Shoulder + Next, Shoulder + Segment);
        Arrow.AddQuad(Head + Segment, Shoulder + Segment, Shoulder + Next, Head + Next);
        Arrow.AddTriangle(Head + Segment, Head + Next, Tip);
    }
    Arrow.Upload(Mesh, Section);
}

void UploadRotationRing(UProceduralMeshComponent& Mesh, int32 Section, FVector Axis)
{
    constexpr int32 Around = 84;
    constexpr int32 AroundTube = 8;
    FGuideMesh Ring;
    Ring.Positions.Reserve(Around * AroundTube);
    Ring.Normals.Reserve(Around * AroundTube);
    Ring.Indices.Reserve(Around * AroundTube * 6);
    const FVector Reference = FMath::Abs(Axis.Z) > .9 ? FVector::ForwardVector : FVector::UpVector;
    const FVector U = FVector::CrossProduct(Reference, Axis).GetSafeNormal();
    const FVector V = FVector::CrossProduct(Axis, U);
    for (int32 Band = 0; Band < Around; ++Band)
    {
        const double Longitude = 2. * UE_DOUBLE_PI * Band / Around;
        const FVector Radial = U * FMath::Cos(Longitude) + V * FMath::Sin(Longitude);
        const FVector Centerline = Radial * FVisuals::RingRadius;
        for (int32 Sample = 0; Sample < AroundTube; ++Sample)
        {
            const double Latitude = 2. * UE_DOUBLE_PI * Sample / AroundTube;
            const FVector Normal = Radial * FMath::Cos(Latitude) + Axis * FMath::Sin(Latitude);
            Ring.AddVertex(Centerline + Normal * FVisuals::RingTubeRadius, Normal);
        }
    }
    for (int32 Band = 0; Band < Around; ++Band)
    {
        const int32 Here = Band * AroundTube;
        const int32 Along = ((Band + 1) % Around) * AroundTube;
        for (int32 Sample = 0; Sample < AroundTube; ++Sample)
        {
            const int32 Across = (Sample + 1) % AroundTube;
            Ring.AddQuad(Here + Sample, Along + Sample, Along + Across, Here + Across);
        }
    }
    Ring.Upload(Mesh, Section);
}

UProceduralMeshComponent* MakeVisual(USceneComponent& Parent, int32 SortPriority)
{
    auto* Mesh = AddAnatomyMesh(Parent);
    Mesh->SetGenerateOverlapEvents(false);
    Mesh->SetCanEverAffectNavigation(false);
    Mesh->SetCastShadow(false);
    Mesh->SetAffectDynamicIndirectLighting(false);
    Mesh->SetVisibleInRayTracing(false);
    Mesh->SetReceivesDecals(false);
    Mesh->TranslucencySortPriority = SortPriority;
    return Mesh;
}

UMaterialInstanceDynamic* AssignTint(UProceduralMeshComponent& Mesh, int32 Section,
    UMaterialInterface& Base, FLinearColor Color, float Opacity)
{
    auto* Material = UMaterialInstanceDynamic::Create(&Base, &Mesh);
    Material->SetVectorParameterValue(TEXT("GuideColor"), Color);
    Material->SetScalarParameterValue(TEXT("GuideOpacity"), Opacity);
    Mesh.SetMaterial(Section, Material);
    return Material;
}
}

bool FAnatomyCutGuideVisuals::Create(UWorld& World)
{
    if (bMissingMaterials) return false;
    auto* PlaneMaterial = LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Game/Anatomy/Materials/M_CutGuidePlane.M_CutGuidePlane"), nullptr, LOAD_NoWarn);
    auto* HandleMaterial = LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Game/Anatomy/Materials/M_CutGuideHandle.M_CutGuideHandle"), nullptr, LOAD_NoWarn);
    if (!PlaneMaterial || !HandleMaterial)
    {
        bMissingMaterials = true;
        UE_LOG(LogTemp, Warning, TEXT("Cut guide materials are unavailable."));
        return false;
    }
    auto* Actor = World.SpawnActor<AActor>();
    if (!Actor) return false;
    GuideActor = Actor;
    Actor->SetActorEnableCollision(false);
    auto* Root = NewObject<USceneComponent>(Actor);
    Actor->SetRootComponent(Root);
    Actor->AddInstanceComponent(Root);
    Root->RegisterComponent();

    auto* PlaneVisual = MakeVisual(*Root, 8);
    PlaneMesh = PlaneVisual;
    UploadPlane(*PlaneVisual);
    AssignTint(*PlaneVisual, 0, *PlaneMaterial, FLinearColor(.055f, .40f, .62f), .16f);
    AssignTint(*PlaneVisual, 1, *PlaneMaterial, FLinearColor(.09f, .69f, .87f), .78f);
    PlaneVisual->SetMaterial(2, PlaneVisual->GetMaterial(0));

    auto* HandlesVisual = MakeVisual(*Root, 16);
    HandlesMesh = HandlesVisual;

    auto* RingsVisual = MakeVisual(*Root, 18);
    RingsMesh = RingsVisual;
    for (int32 Axis = 0; Axis < UE_ARRAY_COUNT(AxisDirections); ++Axis)
    {
        UploadArrow(*HandlesVisual, Axis, AxisDirections[Axis]);
        AssignTint(*HandlesVisual, Axis, *HandleMaterial, AxisColors[Axis], .95f);
        UploadRotationRing(*RingsVisual, Axis, AxisDirections[Axis]);
        RingMaterials[Axis] = AssignTint(*RingsVisual, Axis, *HandleMaterial, AxisColors[Axis], RingOpacity);
    }
    return true;
}

void FAnatomyCutGuideVisuals::Update(UWorld& World, FVector Center, FVector PlaneNormal, FQuat BodyRotation,
    FQuat RingRotation, double HandleScale, bool bUnlimited, double RadiusCm, int32 ActiveRing)
{
    if (Center.ContainsNaN() || PlaneNormal.ContainsNaN() || BodyRotation.ContainsNaN() || RingRotation.ContainsNaN() ||
        !FMath::IsFinite(HandleScale) || HandleScale <= 0.)
    {
        Destroy();
        return;
    }
    const FVector Normal = PlaneNormal.GetSafeNormal();
    if (Normal.IsNearlyZero()) { Destroy(); return; }
    if (GuideActor.IsValid() &&
        (GuideActor->GetWorld() != &World || !PlaneMesh.IsValid() || !HandlesMesh.IsValid() || !RingsMesh.IsValid()))
        Destroy();
    if (!GuideActor.IsValid() && !Create(World)) return;

    BodyRotation.Normalize();
    RingRotation.Normalize();
    if (!RingRotation.GetAxisZ().Equals(Normal, 1.e-6))
        RingRotation = FRotationMatrix::MakeFromZX(Normal, RingRotation.GetAxisX()).ToQuat();
    if (PlaneMesh->IsMeshSectionVisible(0) == bUnlimited || PlaneMesh->IsMeshSectionVisible(2) != bUnlimited)
    {
        PlaneMesh->SetMeshSectionVisible(0, !bUnlimited);
        PlaneMesh->SetMeshSectionVisible(1, !bUnlimited);
        PlaneMesh->SetMeshSectionVisible(2, bUnlimited);
    }
    PlaneMesh->SetWorldTransform(FTransform(RingRotation, Center, FVector(bUnlimited ? PlaneSide : RadiusCm)));
    HandlesMesh->SetWorldTransform(FTransform(BodyRotation, Center, FVector(HandleScale)));
    RingsMesh->SetWorldTransform(FTransform(RingRotation, Center, FVector(HandleScale)));

    if (ActiveRing == HighlightedRing) return;
    HighlightedRing = ActiveRing;
    for (int32 Axis = 0; Axis < UE_ARRAY_COUNT(AxisDirections); ++Axis)
    {
        if (auto* Material = RingMaterials[Axis].Get())
        {
            const bool bActive = Axis == ActiveRing;
            Material->SetVectorParameterValue(TEXT("GuideColor"), bActive ? AxisColors[Axis] * 1.32f : AxisColors[Axis]);
            Material->SetScalarParameterValue(TEXT("GuideOpacity"), bActive ? 1.f : RingOpacity);
        }
    }
}

void FAnatomyCutGuideVisuals::Destroy()
{
    if (AActor* Actor = GuideActor.Get()) Actor->Destroy();
    GuideActor.Reset();
    PlaneMesh.Reset();
    HandlesMesh.Reset();
    RingsMesh.Reset();
    for (auto& Material : RingMaterials) Material.Reset();
    HighlightedRing = INDEX_NONE;
    bMissingMaterials = false;
}

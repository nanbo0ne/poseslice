#include "AnatomyRender.h"

#include "AnatomyPoseRig.h"

#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"

UProceduralMeshComponent* AddAnatomyMesh(USceneComponent& Parent)
{
    AActor* Actor = Parent.GetOwner();
    auto* Component = NewObject<UProceduralMeshComponent>(Actor);
    Component->SetupAttachment(&Parent);
    Component->SetMobility(EComponentMobility::Movable);
    Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Component->SetCastShadow(true);
    Component->SetAffectDistanceFieldLighting(false);
    Actor->AddInstanceComponent(Component);
    Component->RegisterComponent();
    return Component;
}

namespace
{
struct FSectionBuffer
{
    TArray<FVector> Positions, Normals;
    TArray<FVector2D> UVs;
    TArray<FLinearColor> Colors;
    TArray<int32> Indices;
    TMap<uint32, int32> Remap;
};

template <typename IndexType, typename UVAt>
TArray<FProcMeshTangent> MakeTangents(const TArray<FVector>& Positions, const TArray<FVector>& Normals,
    const TArray<IndexType>& Indices, UVAt GetUV)
{
    TArray<FVector> Orientations, Bitangents;
    Orientations.Init(FVector::ZeroVector, Positions.Num());
    Bitangents.Init(FVector::ZeroVector, Positions.Num());
    for (int32 Start = 0; Start < Indices.Num(); Start += 3)
    {
        const int32 A = static_cast<int32>(Indices[Start]);
        const int32 B = static_cast<int32>(Indices[Start + 1]);
        const int32 C = static_cast<int32>(Indices[Start + 2]);
        const FVector Edge1 = Positions[B] - Positions[A];
        const FVector Edge2 = Positions[C] - Positions[A];
        const FVector2D UV1 = GetUV(B) - GetUV(A);
        const FVector2D UV2 = GetUV(C) - GetUV(A);
        const double Determinant = UV1.X * UV2.Y - UV2.X * UV1.Y;
        if (FMath::Abs(Determinant) < 1e-12) continue;
        const FVector Tangent = (Edge1 * UV2.Y - Edge2 * UV1.Y) / Determinant;
        const FVector Bitangent = (Edge2 * UV1.X - Edge1 * UV2.X) / Determinant;
        for (const int32 Index : {A, B, C})
        {
            Orientations[Index] += Tangent;
            Bitangents[Index] += Bitangent;
        }
    }
    TArray<FProcMeshTangent> Result;
    Result.Reserve(Orientations.Num());
    for (int32 Index = 0; Index < Orientations.Num(); ++Index)
    {
        const FVector Normal = Normals[Index];
        FVector Direction = FVector::VectorPlaneProject(Orientations[Index], Normal).GetSafeNormal();
        if (Direction.IsNearlyZero())
        {
            Direction = FVector::CrossProduct(Normal, FMath::Abs(Normal.Z) < .9 ? FVector::UpVector : FVector::RightVector).GetSafeNormal();
        }
        Result.Emplace(Direction, FVector::DotProduct(FVector::CrossProduct(Normal, Direction), Bitangents[Index]) < 0.0);
    }
    return Result;
}
}

void UploadAnatomyMesh(UProceduralMeshComponent& Component, const anatomy_cut::Mesh& Mesh,
    const TArray<UMaterialInstanceDynamic*>& Materials, FAnatomyRenderTopology* Topology)
{
    Component.ClearAllMeshSections();
    TArray<FSectionBuffer> Buffers;
    Buffers.SetNum(FMath::Max(Materials.Num(), 1));
    if (Topology)
    {
        Topology->SourceVertexCount = static_cast<int32>(Mesh.vertices.size());
        Topology->SourceVerticesBySection.Reset();
        Topology->SourceVerticesBySection.SetNum(Buffers.Num());
        Topology->RestTangentsBySection.Reset();
        Topology->RestTangentsBySection.SetNum(Buffers.Num());
        Topology->FlipTangentsBySection.Reset();
        Topology->FlipTangentsBySection.SetNum(Buffers.Num());
    }
    for (const auto& Triangle : Mesh.triangles)
    {
        const int32 Slot = FMath::Clamp(Triangle.material, 0, Buffers.Num() - 1);
        auto& Buffer = Buffers[Slot];
        // ToUnrealPoint mirrors Y, which already converts the outward Blender winding.
        for (const uint32 Index : Triangle.indices)
        {
            if (const int32* Existing = Buffer.Remap.Find(Index))
            {
                Buffer.Indices.Add(*Existing);
                continue;
            }
            const auto& Source = Mesh.vertices[Index];
            const int32 New = Buffer.Positions.Add(ToUnrealPoint(Source.position));
            if (Topology) Topology->SourceVerticesBySection[Slot].Add(static_cast<int32>(Index));
            Buffer.Normals.Add(ToUnrealVector(Source.normal).GetSafeNormal());
            Buffer.UVs.Emplace(Source.uv.x, 1.0 - Source.uv.y);
            if (Source.scatter_weight != 1. || !Buffer.Colors.IsEmpty())
            {
                if (Buffer.Colors.IsEmpty()) Buffer.Colors.Init(FLinearColor::White, New);
                const float Weight = static_cast<float>(Source.scatter_weight);
                Buffer.Colors.Emplace(Weight, Weight, Weight, 1.f);
            }
            Buffer.Remap.Add(Index, New);
            Buffer.Indices.Add(New);
        }
    }
    for (int32 Index = 0; Index < Buffers.Num(); ++Index)
    {
        auto& Buffer = Buffers[Index];
        if (Buffer.Indices.IsEmpty()) continue;
        const auto Tangents = MakeTangents(Buffer.Positions, Buffer.Normals, Buffer.Indices,
            [&Buffer](int32 Wedge) { return Buffer.UVs[Wedge]; });
        if (Topology)
        {
            auto& Directions = Topology->RestTangentsBySection[Index];
            auto& Flip = Topology->FlipTangentsBySection[Index];
            Directions.Reserve(Tangents.Num());
            Flip.Reserve(Tangents.Num());
            for (const auto& Tangent : Tangents)
            {
                Directions.Add(FVector3f(Tangent.TangentX));
                Flip.Add(Tangent.bFlipTangentY);
            }
        }
        Component.CreateMeshSection_LinearColor(Index, Buffer.Positions, Buffer.Indices, Buffer.Normals, Buffer.UVs,
            Buffer.Colors, Tangents, false, false);
        if (Materials.IsValidIndex(Index)) Component.SetMaterial(Index, Materials[Index]);
    }
}

bool UpdateAnatomyMeshPose(UProceduralMeshComponent& Component, const FAnatomyPosedVertices& Pose,
    const FAnatomyRenderTopology& Topology)
{
    if (Topology.SourceVertexCount <= 0 || Topology.SourceVertexCount != Pose.Positions.Num() ||
        Pose.Positions.Num() != Pose.Normals.Num() || Pose.Positions.Num() != Pose.SurfaceRotations.Num() ||
        Component.GetNumSections() == 0 ||
        Component.GetNumSections() > Topology.SourceVerticesBySection.Num()) return false;

    for (int32 Slot = 0; Slot < Topology.SourceVerticesBySection.Num(); ++Slot)
    {
        const auto& Vertices = Topology.SourceVerticesBySection[Slot];
        const auto* Section = Component.GetProcMeshSection(Slot);
        if ((Section ? Section->ProcVertexBuffer.Num() : 0) != Vertices.Num()) return false;
    }

    TArray<FVector> Positions, Normals;
    TArray<FProcMeshTangent> Tangents;
    for (int32 Slot = 0; Slot < Topology.SourceVerticesBySection.Num(); ++Slot)
    {
        const auto& Vertices = Topology.SourceVerticesBySection[Slot];
        if (Vertices.IsEmpty()) continue;
        Positions.SetNumUninitialized(Vertices.Num());
        Normals.SetNumUninitialized(Vertices.Num());
        Tangents.Reset(Vertices.Num());
        const auto& RestTangents = Topology.RestTangentsBySection[Slot];
        const auto& Flip = Topology.FlipTangentsBySection[Slot];
        for (int32 Wedge = 0; Wedge < Vertices.Num(); ++Wedge)
        {
            const int32 Source = Vertices[Wedge];
            // Pose vertices already use Unreal axis orientation, in meters.
            Positions[Wedge] = FVector(Pose.Positions[Source]) * 100.;
            const FVector3f Normal = Pose.Normals[Source];
            Normals[Wedge] = FVector(Normal);
            const FVector3f Tangent = Pose.SurfaceRotations[Source].RotateVector(RestTangents[Wedge]);
            const FVector3f Projected = FVector3f::VectorPlaneProject(Tangent, Normal).GetSafeNormal();
            Tangents.Emplace(FVector(Projected.IsNearlyZero() ? Tangent : Projected), Flip[Wedge]);
        }
        Component.UpdateMeshSection(Slot, Positions, Normals, {}, {}, Tangents);
    }
    return true;
}

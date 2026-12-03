#include "AnatomySkinNormals.h"

#include "AnatomyPoseRig.h"
#include "Async/ParallelFor.h"

namespace
{
template <typename PointAt>
void AccumulateNormals(const anatomy_cut::Mesh& Surface, const TArray<int32>& Welded,
    PointAt Position, TArray<FVector3f>& Sums)
{
    for (const auto& Triangle : Surface.triangles)
    {
        const int32 A = static_cast<int32>(Triangle.indices[0]);
        const int32 B = static_cast<int32>(Triangle.indices[1]);
        const int32 C = static_cast<int32>(Triangle.indices[2]);
        const FVector3f Origin = Position(A);
        // Pose coordinates reflect Y from the source mesh.
        const FVector3f Normal = FVector3f::CrossProduct(Position(C) - Origin, Position(B) - Origin);
        Sums[Welded[A]] += Normal;
        Sums[Welded[B]] += Normal;
        Sums[Welded[C]] += Normal;
    }
}
}

void FAnatomySkinNormals::Build(const anatomy_cut::Mesh& Surface)
{
    TMap<FIntVector, int32> Welded;
    WeldedIndex.Reserve(static_cast<int32>(Surface.vertices.size()));
    for (const auto& Vertex : Surface.vertices)
    {
        const auto P = Vertex.position;
        const FIntVector Key(FMath::RoundToInt(P.x * 1.e6), FMath::RoundToInt(P.y * 1.e6),
            FMath::RoundToInt(P.z * 1.e6));
        int32* Index = Welded.Find(Key);
        if (!Index) Index = &Welded.Add(Key, Welded.Num());
        WeldedIndex.Add(*Index);
    }
    ReferenceNormals.Init(FVector3f::ZeroVector, Welded.Num());
    AccumulateNormals(Surface, WeldedIndex, [&Surface](int32 Index) {
        return AnatomyToPosePoint(Surface.vertices[Index].position);
    }, ReferenceNormals);
    for (auto& Normal : ReferenceNormals) Normal = Normal.GetSafeNormal(1.e-18f);
}

void FAnatomySkinNormals::Update(const anatomy_cut::Mesh& Surface, FAnatomyPosedVertices& Vertices) const
{
    if (Vertices.Positions.Num() != WeldedIndex.Num() || Vertices.Positions.IsEmpty()) return;
    TArray<FVector3f> Deformed;
    Deformed.Init(FVector3f::ZeroVector, ReferenceNormals.Num());
    AccumulateNormals(Surface, WeldedIndex, [&Vertices](int32 Index) { return Vertices.Positions[Index]; }, Deformed);
    ParallelFor(Deformed.Num(), [&Deformed](int32 Index) {
        Deformed[Index] = Deformed[Index].GetSafeNormal(1.e-18f);
    });
    ParallelFor(Vertices.Positions.Num(), [&](int32 Index) {
        const int32 Weld = WeldedIndex[Index];
        if (Deformed[Weld].IsNearlyZero() || ReferenceNormals[Weld].IsNearlyZero()) return;
        const FVector3f Reference = Vertices.SurfaceRotations[Index].RotateVector(ReferenceNormals[Weld]);
        if (FVector3f::DotProduct(Reference, Deformed[Weld]) >= .99999f) return;
        // Retain authored normals while following the deformed tangent plane through tight bends.
        const auto Turn = FQuat4f::FindBetweenNormals(Reference, Deformed[Weld]);
        Vertices.Normals[Index] = Turn.RotateVector(Vertices.Normals[Index]).GetSafeNormal();
    });
}

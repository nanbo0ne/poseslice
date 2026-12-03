#pragma once

#include "AnatomyData.h"

struct FAnatomyRig;
struct FAnatomyPoseFrame;
struct FCutPartData;

// The neutral material patch identifies the opposing thigh even when both skin
// sheets occupy the same place. Distances are positive on the exposed side.
struct FAnatomyThighPatch
{
    static bool ContainsRestFace(FVector3f Center, FVector3f Hip, float Side);
    void Add(FIntVector Triangle, const TArray<FVector3f>& Positions);
    float Clearance(FVector3f Point) const;
    FVector3f CompressionOffset(FVector3f Point, FVector3f Outward) const;
private:
    struct FFace { FVector3f A, B, C, Outward; FBox3f Bounds; };
    TArray<FFace> Faces;
};

// The grid is attached to material points of the anterior hip in the neutral atlas (metres).
class FAnatomyHipFold
{
public:
    void Build(const TArray<FCutPartData>& Parts, const FAnatomyRig& Rig);
    void ApplyCrease(const FAnatomyRig& Rig, FAnatomyPoseFrame& Frame) const;
    void SupportAbdomen(const FAnatomyRig& Rig, const anatomy_cut::Mesh& Skin, FAnatomyPoseFrame& Frame) const;
    void Evaluate(const FAnatomyRig& Rig, const FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const;
    bool ResolveContact(const FAnatomyRig& Rig, const anatomy_cut::Mesh& Skin,
        const FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const;

private:
    static constexpr int32 Columns = 13, Rows = 47;
    struct FSample
    {
        FIntVector Triangle = FIntVector(INDEX_NONE);
        FVector3f Barycentric = FVector3f::ZeroVector;
        FVector3f Rest = FVector3f::ZeroVector;
    };
    struct FPoint
    {
        int32 Vertex, Cell;
        float U, V, Mask;
    };
    struct FSide
    {
        int32 Femur = INDEX_NONE;
        TArray<FSample> Samples;
        TArray<FIntVector> ThighFaces;
        TArray<FIntVector> FrontThighFaces, WallFaces;
        TArray<int32> FrontThighVertices, WallVertices;
        TArray<FPoint> Points;
        struct FPartMap
        {
            int32 Part;
            TArray<FPoint> Surface, Volume;
        };
        TArray<FPartMap> CreaseMaps;
    };
    int32 Pelvis = INDEX_NONE;
    FSide Sides[2];
    struct FContactPoint { int32 Index; FVector3f Rest; };
    struct FContactPart
    {
        int32 Part;
        TArray<FContactPoint> Surface, Volume;
    };
    TArray<FContactPart> ContactParts;
};

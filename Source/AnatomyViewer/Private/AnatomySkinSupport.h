#pragma once

#include "AnatomyData.h"
#include "AnatomyHipFold.h"

struct FAnatomyRig;
struct FCutPartData;
struct FAnatomyPoseFrame;

class FAnatomySkinSupport
{
public:
    void Build(const FAnatomyRig& Rig, const TArray<FCutPartData>& Parts);
    void Apply(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh, FAnatomyPoseFrame& Frame, bool bApplyPressure) const;

private:
    struct FAnchor
    {
        FVector3f RestPoint = FVector3f::ZeroVector;
        FVector3f Direction = FVector3f::ZeroVector;
        float Minimum = 0.f;
        float Strength = 0.f;
        int32 Bone = INDEX_NONE;
    };
    struct FTransfer
    {
        int32 Triangle[3]{};
        FVector3f Barycentric = FVector3f::ZeroVector;
    };
    struct FBoneProbe
    {
        FVector3f RestPoint;
        FVector3f RestSkinPoint;
        int32 Bone;
        float MaxTravel;
        bool bAllowNeighboringFace;
    };
    struct FSoftProbe
    {
        FVector3f RestSkinPoint;
        int32 Vertex;
    };
    struct FSoftCoverage
    {
        int32 Part = INDEX_NONE;
        TArray<FSoftProbe> Surface, Volume;
    };
    struct FHipTransfer
    {
        int32 Vertex;
        FIntVector Triangle;
        FVector3f Barycentric;
    };
    struct FHipTransferPart
    {
        int32 Part;
        TArray<FHipTransfer> Surface, Volume;
    };

    void ResolveBoneProbes(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh,
        FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const;
    void KeepSoftTissuesInside(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh,
        FAnatomyPoseFrame& Frame) const;

    int32 SkinPart = INDEX_NONE;
    int32 FatPart = INDEX_NONE;
    TArray<FAnchor> Anchors;
    TArray<FBoneProbe> BoneProbes;
    TArray<FSoftCoverage> SoftCoverage;
    TArray<FHipTransferPart> HipTransfers;
    TArray<FVector3f> RestWelds;
    TArray<TArray<int32>> SkinNeighbors;
    TArray<FTransfer> SkinWall, FatSurface, FatVolume;
    FAnatomyHipFold HipFold;
};

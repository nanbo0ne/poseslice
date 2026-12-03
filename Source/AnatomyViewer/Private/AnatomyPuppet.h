#pragma once

#include "AnatomyPoseRig.h"
#include "AnatomyRender.h"

// The display shell shares the posed bones but never enters the anatomy or cutting repository.
class FAnatomyPuppet
{
public:
    bool Build(USceneComponent& Parent, const anatomy_cut::Mesh& Skin, const FAnatomyRig& Rig,
        const TArray<UMaterialInstanceDynamic*>& Materials);
    bool IsBuilt() const { return !Pieces.IsEmpty(); }
    void Present(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Bones, bool bVisible);
    void Hide();
    double RigidTriangleError() const;
    bool SaveQaMesh(const FString& Path) const;

private:
    struct FPiece { int32 Bone; UProceduralMeshComponent* Mesh; };
    struct FCover { int32 Joint, Parent; UProceduralMeshComponent* Mesh; };
    struct FJoinPoint
    {
        int32 From, To, Pivot;
        float Alpha;
        FVector3f Rest, Normal;
    };
    struct FJoinJunction { TArray<uint32> Rim; };

    TArray<FPiece> Pieces;
    TArray<FCover> Covers;
    TArray<FJoinPoint> JoinPoints;
    TArray<FJoinJunction> JoinJunctions;
    UProceduralMeshComponent* JoinMesh = nullptr;
    FAnatomyRenderTopology JoinTopology;
};

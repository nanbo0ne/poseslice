#pragma once

#include "AnatomyData.h"

class USceneComponent;
class UProceduralMeshComponent;
class UMaterialInstanceDynamic;
struct FAnatomyPosedVertices;

struct FAnatomyRenderTopology
{
    int32 SourceVertexCount = 0;
    TArray<TArray<int32>> SourceVerticesBySection;
    TArray<TArray<FVector3f>> RestTangentsBySection;
    TArray<TBitArray<>> FlipTangentsBySection;
};

UProceduralMeshComponent* AddAnatomyMesh(USceneComponent& Parent);
void UploadAnatomyMesh(UProceduralMeshComponent& Component, const anatomy_cut::Mesh& Mesh,
    const TArray<UMaterialInstanceDynamic*>& Materials, FAnatomyRenderTopology* Topology = nullptr);
bool UpdateAnatomyMeshPose(UProceduralMeshComponent& Component, const FAnatomyPosedVertices& Pose,
    const FAnatomyRenderTopology& Topology);

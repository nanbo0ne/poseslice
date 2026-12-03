#pragma once

#include "AnatomyData.h"

struct FAnatomyPosedVertices;

struct FAnatomySkinNormals
{
    void Build(const anatomy_cut::Mesh& Surface);
    void Update(const anatomy_cut::Mesh& Surface, FAnatomyPosedVertices& Vertices) const;
    FVector3f At(int32 Index) const { return ReferenceNormals[WeldedIndex[Index]]; }
    int32 WeldAt(int32 Index) const { return WeldedIndex[Index]; }
    int32 WeldCount() const { return ReferenceNormals.Num(); }

private:
    TArray<int32> WeldedIndex;
    TArray<FVector3f> ReferenceNormals;
};

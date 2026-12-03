#pragma once

#include "CoreMinimal.h"

class FJsonObject;
struct FAnatomyData;
struct FAnatomyPoseFrame;
struct FCutPartData;

class FAnatomyPoseCoverageAudit
{
public:
    bool Initialize(const FAnatomyData& Data, const TArray<FCutPartData>& Rest, int32 Skin);
    TSharedRef<FJsonObject> Measure(const FAnatomyData& Data, const TArray<FCutPartData>& Rest,
        const FAnatomyPoseFrame& Frame) const;

private:
    struct FSample
    {
        uint32 Index = 0;
        float RestExposure = 0.f;
        bool bTriangle = false;
    };
    TArray<TArray<FSample>> Parts;
    int32 SkinPart = INDEX_NONE;
};

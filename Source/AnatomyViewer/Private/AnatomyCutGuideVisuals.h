#pragma once

#include "CoreMinimal.h"

class AActor;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;
class UWorld;

class FAnatomyCutGuideVisuals
{
public:
    static constexpr double PlaneSide = 185.;
    static constexpr double RingRadius = 8.25;
    static constexpr double RingTubeRadius = .39;
    static constexpr double ArrowStart = 10.;
    static constexpr double ArrowShoulder = 24.5;
    static constexpr double ArrowEnd = 33.;
    static constexpr double ArrowShaftRadius = 1.85;
    static constexpr double ArrowHeadRadius = 4.15;

    void Update(UWorld& World, FVector Center, FVector PlaneNormal, FQuat BodyRotation, FQuat RingRotation,
        double HandleScale, bool bUnlimited, double RadiusCm, int32 ActiveRing = INDEX_NONE);
    void Destroy();

private:
    bool Create(UWorld& World);

    TWeakObjectPtr<AActor> GuideActor;
    TWeakObjectPtr<UProceduralMeshComponent> PlaneMesh;
    TWeakObjectPtr<UProceduralMeshComponent> HandlesMesh;
    TWeakObjectPtr<UProceduralMeshComponent> RingsMesh;
    TWeakObjectPtr<UMaterialInstanceDynamic> RingMaterials[3];
    int32 HighlightedRing = INDEX_NONE;
    bool bMissingMaterials = false;
};

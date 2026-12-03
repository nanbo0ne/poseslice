#pragma once

#include "CoreMinimal.h"

class APlayerController;
class UCanvas;
struct FAnatomyPoseFrame;
struct FAnatomyRig;

struct FAnatomyPoseGizmo
{
    static void Draw(APlayerController& Controller, UCanvas& Canvas, const FTransform& Body,
        const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone, bool bRotate, bool bShowSkeleton);

    // Coordinates are viewport pixels. A joint marker returns a zero axis.
    static bool Pick(APlayerController& Controller, FVector2D Cursor, const FTransform& Body,
        const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone, bool bRotate,
        int32& OutBone, FVector3f& OutRestAxis, FVector2D& OutCursorTangent, double& OutPixelsPerRadian,
        TArray<FVector2D>* OutArc = nullptr, double* OutArcAngle = nullptr);
};

#pragma once

#include "AnatomyFbx.h"
#include "AnatomyPoseRig.h"

class SWidget;

enum class EAnatomyPepApplication : uint8 { Automatic, Standing, Overlay };

struct FAnatomyPoseDrag
{
    int32 Bone = INDEX_NONE;
    int32 FixedEndpoint = INDEX_NONE;
    FVector PlaneOrigin = FVector::ZeroVector;
    FVector PlaneNormal = FVector::ZeroVector;
    FVector OffsetFromHandle = FVector::ZeroVector;
    FVector3f LastGoal = FVector3f::ZeroVector;
    FVector3f StartGoal = FVector3f::ZeroVector;
    FVector3f RestAxis = FVector3f::ZeroVector;
    FVector2D StartCursor = FVector2D::ZeroVector;
    FVector2D ScreenTangent = FVector2D::ZeroVector;
    double PixelsPerRadian = 0.;
    TArray<FVector2D> RotationArc;
    double InitialArcAngle = 0.;
    double CurrentArcAngle = 0.;
    bool bChanged = false;
    FAnatomyPose StartPose;
};

struct FAnatomyPoseState
{
    TSharedPtr<const FAnatomyRig, ESPMode::ThreadSafe> Rig;
    TMap<FString, TSharedPtr<const FAnatomyContactRoom, ESPMode::ThreadSafe>> ContactRooms;
    TSharedPtr<const FAnatomyPoseFrame, ESPMode::ThreadSafe> Displayed;
    TSharedPtr<TArray<FCutPartData>, ESPMode::ThreadSafe> CutRepository;
    int64 CutPoseRevision = -1;

    FAnatomyPose Desired, DisplayedInput;
    TArray<FAnatomyPose> Undo;
    TOptional<FAnatomyPoseDrag> Drag;
    int32 SelectedBone = INDEX_NONE;
    bool bMode = false;
    bool bShowActionSkeleton = true;
    bool bSoftTissuePressure = true;
    bool bRotateControls = false;
    bool bEvaluating = false;
    bool bPlaying = false;
    bool bScrubbing = false;
    bool bImporting = false;
    double LastEvaluation = 0.;
    double FrameIntervalAverage = 0.;
    double LastPresented = 0.;
    double CutMs = 0.;
    int64 Requested = 0;
    int64 Presented = 0;
    int64 Generation = 0;
    FString Message;

    TArray<FAnatomyFbxClip> Clips;
    EAnatomyPepApplication PepApplication = EAnatomyPepApplication::Automatic;
    int32 ClipIndex = INDEX_NONE;
    double Time = 0.;
    double DisplayedTime = 0.;
    double PlaybackTime = 0.;
    FString MotionFile;
    TArray<FString> SourceNodes;
    TMap<EAnatomyHumanoidJoint, FString> SourceOverrides;
    TMap<EAnatomyHumanoidJoint, FString> DetectedBones;
    bool bMapping = false;
};

#pragma once

#include "AnatomyData.h"
#include "AnatomySkinNormals.h"
#include "AnatomySkinSupport.h"

struct FCutPartData;

struct FAnatomyRigBone
{
    FString Id;
    FString Region;
    int32 Parent = INDEX_NONE;
    FVector3f Head = FVector3f::ZeroVector;
    FVector3f Tail = FVector3f::ZeroVector;
    FVector3f Hinge = FVector3f::ZeroVector;
    float MinAngle = -180.f;
    float MaxAngle = 180.f;
    float Radius = 0.f;

    FText Label() const;
};

struct FAnatomyBoneWeights
{
    uint16 Bones[4]{};
    float Weights[4]{};
};

enum class EAnatomyTissue : uint8 { Rigid, Skin, Muscle, Organ, Conduit, Fat };

struct FAnatomyPartBinding
{
    TArray<FAnatomyBoneWeights> Surface, Volume;
    EAnatomyTissue Tissue = EAnatomyTissue::Rigid;
};

struct FAnatomyRig
{
    TArray<FAnatomyRigBone> Bones;
    TMap<FString, int32> BoneIndices;
    TArray<FAnatomyPartBinding> Parts;
    FAnatomySkinNormals SkinNormals;
    FAnatomySkinSupport SkinSupport;
    int32 SkinPart = INDEX_NONE;
    bool Load(const FAnatomyData& Data, const TArray<FCutPartData>& Geometry, FString& Error);
    int32 Find(const FString& Id) const;
};

struct FAnatomyPose
{
    TArray<FQuat4f> Rotations;
    FVector3f Translation = FVector3f::ZeroVector;
    bool bNeutral = true;
};

struct FAnatomyPosedBone
{
    FVector3f Head = FVector3f::ZeroVector;
    FQuat4f Rotation = FQuat4f::Identity;
};

struct FAnatomyPosedVertices
{
    TArray<FVector3f> Positions, Normals;
    TArray<FQuat4f> SurfaceRotations;
};

struct FAnatomyPosedPart
{
    FAnatomyPosedVertices Surface, Volume;
    FBox3d Bounds = FBox3d(ForceInit);
};

struct FAnatomyPoseFrame
{
    int64 Revision = 0;
    TArray<FAnatomyPosedPart> Parts;
    TArray<FAnatomyPosedBone> Bones;
    double EvaluationMs = 0.;
    bool bPreview = false;
};

using FAnatomyContactRoom = TArray<anatomy_cut::PreparedMesh>;

FVector3f AnatomyToPosePoint(anatomy_cut::Vec3 Point);
FQuat4f ClampAnatomyJoint(const FAnatomyRigBone& Bone, FQuat4f Rotation);
TArray<FAnatomyPosedBone> AnatomyForwardKinematics(const FAnatomyRig& Rig, const FAnatomyPose& Pose);
void SetAnatomyLimbTarget(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 EndBone, FVector3f Goal);
int32 AnatomyLimbPoleEndpoint(const FAnatomyRig& Rig, int32 Joint);
bool SetAnatomyLimbPole(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 Joint, int32 End, FVector3f Goal);
void SetAnatomyPoseRotation(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 Joint, FQuat4f Rotation);
FAnatomyPoseFrame EvaluateAnatomyPose(const FAnatomyRig& Rig, const TArray<FCutPartData>& Geometry,
    const FAnatomyPose& Pose, const FTransform& BodyTransform, const FAnatomyContactRoom* Room,
    int64 Revision, const TBitArray<>* PreviewParts = nullptr, bool bSelfContact = true, bool bSoftTissuePressure = true);
TSharedRef<TArray<FCutPartData>, ESPMode::ThreadSafe> MakePosedAnatomyRepository(
    const TArray<FCutPartData>& Rest, const FAnatomyPoseFrame& Pose);

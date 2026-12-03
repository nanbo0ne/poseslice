#pragma once

#include "CoreMinimal.h"

enum class EAnatomyHumanoidJoint : uint8
{
    Pelvis, Spine, Chest, Neck, Head,
    LeftClavicle, LeftUpperArm, LeftForearm, LeftHand,
    RightClavicle, RightUpperArm, RightForearm, RightHand,
    LeftThigh, LeftCalf, LeftFoot, LeftToe,
    RightThigh, RightCalf, RightFoot, RightToe,
    MidSpine,
    Count,
};

const TCHAR* AnatomyHumanoidJointName(EAnatomyHumanoidJoint Joint);

struct FAnatomyFbxRotationKey
{
    double Seconds = 0.;
    FQuat Rotation = FQuat::Identity;
};

struct FAnatomyFbxTrack
{
    EAnatomyHumanoidJoint Joint = EAnatomyHumanoidJoint::Pelvis;
    FString SourceBone;
    TArray<FAnatomyFbxRotationKey> Keys;
};

struct FAnatomyFbxHeightKey
{
    double Seconds = 0.;
    double HeightCm = 0.;
};

struct FAnatomyFbxClip
{
    FString Name;
    double DurationSeconds = 0.;
    TArray<FAnatomyFbxTrack> Tracks;
    TArray<FAnatomyFbxHeightKey> PelvisHeight;
    bool bIsPep = false;
    bool bFullPep = false;

    // Rest-relative rotation in canonical body axes: +X forward, +Y right, +Z up.
    // Apply before the joint's rest rotation, then compose with the posed parent.
    bool SampleRotation(EAnatomyHumanoidJoint Joint, double Seconds, FQuat& Out) const;

    // Pelvis displacement along +Z since the start of the take, in source centimeters.
    double SamplePelvisHeightCm(double Seconds) const;
};

struct FAnatomyFbxImportReport
{
    // Stable, hierarchical source names suitable for use as bone-map overrides.
    TArray<FString> AvailableNodes;
    TMap<EAnatomyHumanoidJoint, FString> MappedBones;
};

// Worker-safe. Overrides take precedence over automatic matching; an empty value unmaps a joint.
// Report, when provided, includes source node names even when automatic mapping is incomplete.
bool LoadAnatomyFbxAnimations(const FString& Filename, TArray<FAnatomyFbxClip>& Out, FString& Error,
    const TMap<EAnatomyHumanoidJoint, FString>* Overrides = nullptr, FAnatomyFbxImportReport* Report = nullptr);

#include "AnatomyPep.h"

#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "XmlFile.h"

#include <charconv>

namespace
{
using EJoint = EAnatomyHumanoidJoint;

enum class EPepBasis : uint8
{
    Reference, Hips, Spine, LeftArm, RightArm, RightLeg, LeftFoot, RightFoot, LeftToe, RightToe
};

struct FPepJoint
{
    const TCHAR* Name;
    EJoint Target;
    EPepBasis ParentBasis;
    EPepBasis JointBasis;
};

constexpr FPepJoint PepJoints[] = {
    {TEXT("hips_bb_"), EJoint::Pelvis, EPepBasis::Reference, EPepBasis::Hips},
    {TEXT("spine_bb_"), EJoint::Spine, EPepBasis::Hips, EPepBasis::Spine},
    {TEXT("spine1_bb_"), EJoint::MidSpine, EPepBasis::Spine, EPepBasis::Spine},
    {TEXT("spine2_bb_"), EJoint::Chest, EPepBasis::Spine, EPepBasis::Spine},
    {TEXT("neck_bb_"), EJoint::Neck, EPepBasis::Spine, EPepBasis::Spine},
    {TEXT("head_bb_"), EJoint::Head, EPepBasis::Spine, EPepBasis::Spine},
    {TEXT("leftshoulder_bb_"), EJoint::LeftClavicle, EPepBasis::Spine, EPepBasis::LeftArm},
    {TEXT("leftarm_bb_"), EJoint::LeftUpperArm, EPepBasis::LeftArm, EPepBasis::LeftArm},
    {TEXT("leftforearm_bb_"), EJoint::LeftForearm, EPepBasis::LeftArm, EPepBasis::LeftArm},
    {TEXT("lefthand_bb_"), EJoint::LeftHand, EPepBasis::LeftArm, EPepBasis::LeftArm},
    {TEXT("rightshoulder_bb_"), EJoint::RightClavicle, EPepBasis::Spine, EPepBasis::RightArm},
    {TEXT("rightarm_bb_"), EJoint::RightUpperArm, EPepBasis::RightArm, EPepBasis::RightArm},
    {TEXT("rightforearm_bb_"), EJoint::RightForearm, EPepBasis::RightArm, EPepBasis::RightArm},
    {TEXT("righthand_bb_"), EJoint::RightHand, EPepBasis::RightArm, EPepBasis::RightArm},
    {TEXT("leftupleg_bb_"), EJoint::LeftThigh, EPepBasis::Hips, EPepBasis::Hips},
    {TEXT("leftleg_bb_"), EJoint::LeftCalf, EPepBasis::Hips, EPepBasis::Hips},
    {TEXT("leftfoot_bb_"), EJoint::LeftFoot, EPepBasis::Hips, EPepBasis::LeftFoot},
    {TEXT("lefttoebase_bb_"), EJoint::LeftToe, EPepBasis::LeftFoot, EPepBasis::LeftToe},
    {TEXT("rightupleg_bb_"), EJoint::RightThigh, EPepBasis::Hips, EPepBasis::RightLeg},
    {TEXT("rightleg_bb_"), EJoint::RightCalf, EPepBasis::RightLeg, EPepBasis::RightLeg},
    {TEXT("rightfoot_bb_"), EJoint::RightFoot, EPepBasis::RightLeg, EPepBasis::RightFoot},
    {TEXT("righttoebase_bb_"), EJoint::RightToe, EPepBasis::RightFoot, EPepBasis::RightToe},
};

FQuat PepRestBasis(EPepBasis Basis)
{
    // Standard Pose Studio T-pose axes, checked against the Celsys bone guide and example.
    // Source: character left +X, up +Y, forward +Z. Bilateral bone X directions are mirrored.
    const FQuat Hips(FVector::ZAxisVector, -UE_HALF_PI);
    const FQuat RightLeg = Hips * FQuat(FVector::YAxisVector, UE_PI);
    const FQuat FootPitch(FVector::YAxisVector, FMath::DegreesToRadians(-62.));
    const FQuat ToePitch(FVector::YAxisVector, -UE_HALF_PI);
    switch (Basis)
    {
    case EPepBasis::Hips: return Hips;
    case EPepBasis::Spine: return FQuat(FVector(1., 1., 0.).GetSafeNormal(), UE_PI);
    case EPepBasis::RightArm: return FQuat(FVector::XAxisVector, UE_PI);
    case EPepBasis::RightLeg: return RightLeg;
    case EPepBasis::LeftFoot: return Hips * FootPitch;
    case EPepBasis::RightFoot: return RightLeg * FootPitch;
    case EPepBasis::LeftToe: return Hips * ToePitch;
    case EPepBasis::RightToe: return RightLeg * ToePitch;
    default: return FQuat::Identity;
    }
}

bool ParseRotation(const FString& Text, FQuat& Out)
{
    TArray<FString> Values;
    Text.ParseIntoArrayWS(Values);
    if (Values.Num() != 4) return false;
    double Value[4]{};
    for (int32 Index = 0; Index != 4; ++Index)
    {
        const FTCHARToUTF8 Utf8(*Values[Index]);
        const char* Begin = Utf8.Get();
        const char* End = Begin + Utf8.Length();
        if (Begin != End && *Begin == '+') ++Begin;
        const auto Parsed = std::from_chars(Begin, End, Value[Index]);
        if (Parsed.ec != std::errc() || Parsed.ptr != End || !FMath::IsFinite(Value[Index])) return false;
    }
    // The PEP attribute stores the scalar first, unlike FQuat's constructor.
    Out = FQuat(Value[1], Value[2], Value[3], Value[0]);
    const double Norm = Out.SizeSquared();
    if (!FMath::IsFinite(Norm) || Norm < .5 || Norm > 1.5) return false;
    Out.Normalize();
    return true;
}
}

bool LoadAnatomyPepPose(const FString& Filename, FAnatomyFbxClip& Out, FString& Error)
{
    Error.Reset();
    const int64 Size = IFileManager::Get().FileSize(*Filename);
    FString Input;
    if (Size <= 0 || Size > 1024 * 1024 || !FFileHelper::LoadFileToString(Input, *Filename))
    {
        Error = TEXT("无法读取 PEP 文件，或文件大小超出支持范围。");
        return false;
    }
    int32 ElementCount = 0;
    for (const TCHAR Character : Input)
        ElementCount += Character == TCHAR('<');
    if (Input.Contains(TEXT("<!DOCTYPE")) || Input.Contains(TEXT("<!ENTITY")) || ElementCount > 4096)
    {
        Error = TEXT("PEP 文件包含不支持的 XML 结构。");
        return false;
    }

    const FXmlFile Xml(Input, EConstructMethod::ConstructFromBuffer);
    const FXmlNode* Root = Xml.GetRootNode();
    const FXmlNode* Pose = Root ? Root->FindChildNode(TEXT("pose")) : nullptr;
    if (!Xml.IsValid() || !Root || Root->GetTag() != TEXT("celsysdocument") ||
        Root->GetAttribute(TEXT("version")) != TEXT("1.0.0") ||
        !Pose || Pose->GetAttribute(TEXT("version")) != TEXT("1.0.0"))
    {
        Error = TEXT("无法识别此 PEP。支持 Pose Studio 1.0.0 的静态姿势文件。");
        return false;
    }

    TMap<FString, FQuat> Source;
    TArray<const FXmlNode*> Pending;
    Pending.Add(Pose);
    while (!Pending.IsEmpty())
    {
        const FXmlNode* Node = Pending.Pop(EAllowShrinking::No);
        for (const FXmlNode* Child : Node->GetChildrenNodes())
            if (Child->GetTag() == TEXT("node")) Pending.Add(Child);
        if (Node == Pose) continue;

        FString Name = Node->GetAttribute(TEXT("name")).ToLower();
        bool bSupported = false;
        for (const auto& Joint : PepJoints)
            bSupported |= Name == Joint.Name;
        if (!bSupported) continue;

        FQuat Rotation;
        if (Source.Contains(Name) || !ParseRotation(Node->GetAttribute(TEXT("rotquat")), Rotation))
        {
            Error = FString::Printf(TEXT("PEP 关节 %s 的旋转无效，或同名关节重复。"), *Name);
            return false;
        }
        Source.Add(MoveTemp(Name), Rotation);
    }

    FAnatomyFbxClip Result;
    Result.Name = FPaths::GetBaseFilename(Filename);
    Result.bIsPep = true;
    Result.bFullPep = Source.Contains(TEXT("hips_bb_")) && Source.Contains(TEXT("spine_bb_")) &&
        (Source.Contains(TEXT("spine1_bb_")) || Source.Contains(TEXT("spine2_bb_"))) &&
        Source.Contains(TEXT("leftarm_bb_")) && Source.Contains(TEXT("rightarm_bb_")) &&
        Source.Contains(TEXT("leftupleg_bb_")) && Source.Contains(TEXT("rightupleg_bb_"));
    for (const auto& Joint : PepJoints)
    {
        FString SourceName = Joint.Name;
        const FQuat* LocalRotation = Source.Find(SourceName);
        if (!LocalRotation) continue;

        const FQuat Relative = (PepRestBasis(Joint.ParentBasis) * *LocalRotation *
            PepRestBasis(Joint.JointBasis).Inverse()).GetNormalized();
        // Express the relative rotation in the same body axes as a retargeted FBX.
        // Reflections flip the sign of the axial vector compared to position axes.
        const FQuat Canonical(-Relative.Z, Relative.X, -Relative.Y, Relative.W);
        auto& Track = Result.Tracks.AddDefaulted_GetRef();
        Track.Joint = Joint.Target;
        Track.SourceBone = MoveTemp(SourceName);
        Track.Keys.Add({0., Canonical});
    }
    if (Result.Tracks.IsEmpty())
    {
        Error = TEXT("PEP 中没有可匹配的标准人体关节。");
        return false;
    }
    Out = MoveTemp(Result);
    return true;
}

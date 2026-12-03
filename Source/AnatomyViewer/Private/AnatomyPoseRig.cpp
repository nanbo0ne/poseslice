#include "AnatomyPoseRig.h"
#include "AnatomyLanguage.h"
#include "AnatomyFlexionContact.h"

#include "AnatomyRuntime.h"
#include "Async/ParallelFor.h"
#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/MemoryReader.h"
#include <cmath>

namespace
{
constexpr float MinBoneLength = .001f;
constexpr float ContactReach = .043f;
constexpr float MaxCompression = .046f;

FVector3f ReadPoint(const FJsonObject& Object, const TCHAR* Name)
{
    const TArray<TSharedPtr<FJsonValue>>* Values = nullptr;
    double X = 0., Y = 0., Z = 0.;
    if (Object.TryGetArrayField(Name, Values) && Values->Num() == 3 &&
        (*Values)[0]->TryGetNumber(X) && (*Values)[1]->TryGetNumber(Y) && (*Values)[2]->TryGetNumber(Z))
    {
        return FVector3f(float(X), -float(Y), float(Z));
    }
    return FVector3f(NAN);
}

bool ReadWeights(const FString& Root, const FString& Path, size_t Count, int32 BoneCount,
    TArray<FAnatomyBoneWeights>& Output)
{
    TArray<uint8> Bytes;
    if (!Path.StartsWith(TEXT("pose/")) || !FPaths::IsRelative(Path) || Path.Contains(TEXT("..")) ||
        !FFileHelper::LoadFileToArray(Bytes, *FPaths::Combine(Root, Path)) ||
        Count > MAX_int32 || uint64(Bytes.Num()) != 8ull + 24ull * Count ||
        FMemory::Memcmp(Bytes.GetData(), "ANW1", 4) != 0) return false;

    FMemoryReader Reader(Bytes);
    Reader.Seek(4);
    uint32 VertexCount = 0;
    Reader << VertexCount;
    if (VertexCount != Count) return false;
    Output.SetNumUninitialized(VertexCount);
    for (auto& Row : Output)
    {
        for (auto& Bone : Row.Bones) Reader << Bone;
        for (auto& Weight : Row.Weights) Reader << Weight;
        float Sum = 0.f;
        for (int32 Index = 0; Index < 4; ++Index)
        {
            const float Weight = Row.Weights[Index];
            if (!FMath::IsFinite(Weight) || Weight < 0.f || Row.Bones[Index] >= BoneCount) return false;
            Sum += Weight;
        }
        if (FMath::Abs(Sum - 1.f) > .005f) return false;
        for (auto& Weight : Row.Weights) Weight /= Sum;
    }
    return !Reader.IsError();
}

EAnatomyTissue TissueFor(const FString& Mode)
{
    if (Mode == TEXT("skin")) return EAnatomyTissue::Skin;
    if (Mode == TEXT("muscle")) return EAnatomyTissue::Muscle;
    if (Mode == TEXT("organ")) return EAnatomyTissue::Organ;
    if (Mode == TEXT("conduit")) return EAnatomyTissue::Conduit;
    if (Mode == TEXT("approx") || Mode == TEXT("fat")) return EAnatomyTissue::Fat;
    return EAnatomyTissue::Rigid;
}

// The throat spans the neck and the underside of the mandible. A horizontal
// transition puts most of their relative motion into a few rows below the chin.
void BindThroat(const anatomy_cut::Mesh& Mesh, TArray<FAnatomyBoneWeights>& Weights,
    int32 Neck, int32 Head, int32 Jaw, bool bExterior)
{
    for (int32 Index = 0; Index < Weights.Num(); ++Index)
    {
        const auto Rest = AnatomyToPosePoint(Mesh.vertices[Index].position);
        if (Rest.Z <= 1.44f || Rest.Z >= 1.65f || Rest.Y <= -.046f || FMath::Abs(Rest.X) >= .13f) continue;
        auto& Row = Weights[Index];
        float N = 0.f, H = 0.f, J = 0.f;
        TArray<TPair<uint16, float>, TInlineAllocator<7>> Slots;
        for (int32 Slot = 0; Slot < 4; ++Slot)
        {
            const auto Bone = Row.Bones[Slot];
            const float Weight = Row.Weights[Slot];
            if (Bone == Neck) N += Weight;
            else if (Bone == Head) H += Weight;
            else if (Bone == Jaw) J += Weight;
            else if (Weight > 0.f) Slots.Emplace(Bone, Weight);
        }
        const float Total = N + H + J;
        if (Total < UE_SMALL_NUMBER || (!bExterior && N < UE_SMALL_NUMBER)) continue;
        const float Mask = FMath::SmoothStep(-.046f, .025f, Rest.Y) *
            (1.f - FMath::SmoothStep(.085f, .13f, FMath::Abs(Rest.X))) *
            FMath::SmoothStep(1.44f, 1.48f, Rest.Z) * (1.f - FMath::SmoothStep(1.606f, 1.65f, Rest.Z));
        const float Height = Rest.Z + .35f * FMath::Clamp(Rest.Y + .02f, -.03f, .095f);
        const float Upper = FMath::Lerp(H + J, Total * FMath::SmoothStep(1.50f, 1.612f, Height), Mask);
        // Keep the authored mandible attachment for independent jaw movement.
        // Additional cranial support belongs to the skull.
        const float Mandible = FMath::Min(J, Upper);
        Slots.Emplace(Neck, Total - Upper);
        Slots.Emplace(Head, Upper - Mandible);
        Slots.Emplace(Jaw, Mandible);
        Slots.StableSort([](const auto& A, const auto& B) { return A.Value > B.Value; });
        Row = {};
        float Kept = 0.f;
        for (int32 Slot = 0; Slot < FMath::Min(4, Slots.Num()); ++Slot)
        {
            Row.Bones[Slot] = Slots[Slot].Key;
            Row.Weights[Slot] = Slots[Slot].Value;
            Kept += Row.Weights[Slot];
        }
        for (float& Weight : Row.Weights) Weight /= Kept;
    }
}

float CapsuleRadius(const FString& Id, float Length)
{
    if (Id.Contains(TEXT("_twist_"))) return 0.f;
    if (Id == TEXT("pelvis")) return .132f;
    if (Id == TEXT("head")) return .087f;
    if (Id == TEXT("chest")) return .142f;
    if (Id == TEXT("spine") || Id.StartsWith(TEXT("spine_"))) return .116f;
    if (Id == TEXT("neck")) return .050f;
    if (Id.StartsWith(TEXT("thigh"))) return .069f;
    if (Id.StartsWith(TEXT("calf"))) return .044f;
    if (Id.StartsWith(TEXT("upperarm"))) return .037f;
    if (Id.StartsWith(TEXT("forearm"))) return .028f;
    if (Id.StartsWith(TEXT("clavicle"))) return .043f;
    if (Id.StartsWith(TEXT("hand"))) return .024f;
    if (Id.StartsWith(TEXT("foot"))) return .028f;
    if (Id.StartsWith(TEXT("toe"))) return .016f;
    if (Id.StartsWith(TEXT("jaw"))) return .033f;
    if (Id.Contains(TEXT("thumb")) || Id.Contains(TEXT("index")) || Id.Contains(TEXT("middle")) ||
        Id.Contains(TEXT("ring")) || Id.Contains(TEXT("pinky")) || Id.Contains(TEXT("little")))
        return FMath::Clamp(Length * .28f, .005f, .011f);
    return 0.f;
}

const TCHAR* FingerName(const FString& Id)
{
    if (Id.StartsWith(TEXT("thumb_"))) return TEXT("拇指");
    if (Id.StartsWith(TEXT("index_"))) return TEXT("食指");
    if (Id.StartsWith(TEXT("middle_"))) return TEXT("中指");
    if (Id.StartsWith(TEXT("ring_"))) return TEXT("无名指");
    if (Id.StartsWith(TEXT("pinky_"))) return TEXT("小指");
    return nullptr;
}

void SetJointLimits(FAnatomyRigBone& Bone)
{
    const FVector3f Direction = (Bone.Tail - Bone.Head).GetSafeNormal();
    if (Bone.Id.StartsWith(TEXT("calf")))
    {
        Bone.Hinge = -FVector3f::XAxisVector;
        Bone.MinAngle = -6.f;
        Bone.MaxAngle = 145.f;
    }
    else if (Bone.Id.StartsWith(TEXT("forearm")) && !Bone.Id.Contains(TEXT("_twist_")))
    {
        Bone.Hinge = FVector3f::CrossProduct(Direction, FVector3f::YAxisVector).GetSafeNormal();
        Bone.MinAngle = -7.f;
        Bone.MaxAngle = 153.f;
    }
    else if (Bone.Id.StartsWith(TEXT("jaw")))
    {
        Bone.Hinge = -FVector3f::XAxisVector;
        Bone.MinAngle = -2.f;
        Bone.MaxAngle = 29.f;
    }
    else if (Bone.Id == TEXT("neck") || Bone.Id == TEXT("head"))
    {
        Bone.MaxAngle = 75.f;
    }
    else if (Bone.Id.StartsWith(TEXT("spine")) || Bone.Id == TEXT("chest"))
    {
        Bone.MaxAngle = 39.f;
    }
    else if (Bone.Id.StartsWith(TEXT("hand")) || Bone.Id.StartsWith(TEXT("foot")))
    {
        Bone.MaxAngle = 76.f;
    }
    else if (Bone.Id.StartsWith(TEXT("clavicle")) || Bone.Id.StartsWith(TEXT("scapula")))
    {
        Bone.MaxAngle = 38.f;
    }
    else if (Bone.Id.StartsWith(TEXT("thigh_"))) Bone.MaxAngle = 135.f;
    else if (Bone.Id.StartsWith(TEXT("upperarm_"))) Bone.MaxAngle = 165.f;
    else if (Bone.Id.StartsWith(TEXT("toe_"))) Bone.MaxAngle = 60.f;
    else if (Bone.Id.StartsWith(TEXT("cervical_")) || Bone.Id.StartsWith(TEXT("vertebra_"))) Bone.MaxAngle = 12.f;
    else if (Bone.Id.StartsWith(TEXT("eye_"))) Bone.MaxAngle = 38.f;
    else if (FingerName(Bone.Id))
    {
        const bool bThumb = Bone.Id.StartsWith(TEXT("thumb_"));
        if (Bone.Id.Contains(TEXT("_01_"))) Bone.MaxAngle = bThumb ? 55.f : 92.f;
        else
        {
            Bone.Hinge = FVector3f::CrossProduct(Direction, -FVector3f::ZAxisVector).GetSafeNormal();
            Bone.MinAngle = -12.f;
            Bone.MaxAngle = bThumb ? 88.f : 100.f;
        }
    }
}

struct FBoneDeformation
{
    FQuat4f Real = FQuat4f::Identity;
    FQuat4f Dual = FQuat4f(0.f, 0.f, 0.f, 0.f);
    FVector3f Translation = FVector3f::ZeroVector;
    FVector3f RestAxis = FVector3f::ZeroVector;
    float Length = 0.f;
    float Bulge = 0.f;
    float ContactBulge = .23f;
};

struct FHipShape
{
    static constexpr float PelvisEnd = -.115f;
    static constexpr float ThighEnd = .200f;
    static constexpr float EndBlend = .048f;
    static constexpr float TangentLength = (ThighEnd - PelvisEnd) * 1.22f;
    static constexpr float PeakStart = .070f;
    static constexpr float PeakCenter = .155f;
    static constexpr float PeakEnd = .240f;
    FVector3f RestHead;
    FVector3f RestAxis;
    FVector3f PelvisDirection;
    FVector3f ThighDirection;
    FVector3f FrontOuter;
    FVector3f FrontRadial;
    FVector3f ThighHead;
    FQuat4f ThighRotation;
    float Side;
    float PoseWeight;
    float FrontWeight;
    float FemurTransfer;
    float PelvisTransfer;
    int32 PelvisIndex;
    int32 ThighIndex;
    FQuat4f PelvisRotation;
    FVector3f PelvisHip;
    float SegmentStrength;
    float InnerStart;
    float InnerEnd;
    FVector3f BodyForward;
    FVector3f BodyUp;
    FVector3f BendInRest;
    float HalfAngleTangent;
    float ForwardSupport;
    float DeepWallBinding;

    // The two inner surfaces approach at different material heights. Estimate
    // their meeting line from their own rigid directions and the local thickness.
    void SupportAnteriorFold(FVector3f Rest, EAnatomyTissue Tissue, FVector3f& Position) const
    {
        const float SideX = Side * Rest.X;
        if (ForwardSupport <= 0.f || SideX <= .005f || SideX >= .22f || Rest.Y <= -.025f) return;
        const FVector3f Offset = Rest - RestHead;
        const float Along = FVector3f::DotProduct(Offset, RestAxis);
        const FVector3f Radius = Offset - Along * RestAxis;
        const float FrontDepth = FVector3f::DotProduct(Radius, BendInRest);
        const float Strength = ForwardSupport * FMath::SmoothStep(.012f, .068f, FrontDepth) *
            FMath::SmoothStep(.61f, .68f, Rest.Z) * (1.f - FMath::SmoothStep(1.14f, 1.26f, Rest.Z)) *
            FMath::SmoothStep(.005f, .065f, SideX) * (1.f - FMath::SmoothStep(.16f, .22f, SideX)) *
            (Tissue == EAnatomyTissue::Organ ? .24f : 1.f);
        if (Strength <= 0.f) return;
        const FVector3f Body = PelvisHip + PelvisRotation.RotateVector(Offset);
        const FVector3f Leg = ThighHead + ThighRotation.RotateVector(Offset);
        const float Alignment = FVector3f::DotProduct(PelvisDirection, ThighDirection);
        // The inside surfaces approach a common crease near a right-angle bend.
        // In deeper flexion they overlap in projection and the contact region broadens again.
        // The inner groin is shared by both hips and should not be pulled into either leg's crease.
        const float CreaseWeight = FMath::SmoothStep(.52f, .92f, HalfAngleTangent) *
            FMath::SmoothStep(-.26f, .06f, Alignment) * FMath::SmoothStep(.040f, .075f, SideX);
        const float Span = FMath::Clamp(FrontDepth * HalfAngleTangent + .059f, .082f, .255f);
        const float Band = 1.f - FMath::SmoothStep(Span + .002f, Span + .095f, FMath::Abs(Along));
        if (Band > 0.f)
        {
            const FVector3f A = Body - (Along + Span) * PelvisDirection;
            const FVector3f B = Leg + (Span - Along) * ThighDirection;
            const FVector3f AB = B - A;
            const float Denom = FMath::Max(.001f, 1.f - Alignment * Alignment);
            const float U = FVector3f::DotProduct(AB, PelvisDirection), V = FVector3f::DotProduct(AB, ThighDirection);
            const float Ta = FMath::Clamp((U - Alignment * V) / Denom, .004f, 1.5f * Span);
            const float Tb = FMath::Clamp((V - Alignment * U) / Denom, .004f, 1.5f * Span);
            const float T = .5f + .5f * Along / Span;
            const FVector3f Target = Along < -Span ? Body : Along > Span ? Leg :
                FMath::CubicInterp(A, (2.4f * Ta) * PelvisDirection, B, (2.4f * Tb) * ThighDirection, T);
            FVector3f Fold = Target;
            const float LocalWeight = (T > 0.f && T < 1.f) ?
                CreaseWeight * FMath::SmoothStep(-.070f, .005f, Along) : 0.f;
            if (LocalWeight > 0.f)
            {
                const FVector3f BodyTip = A + Ta * PelvisDirection;
                const FVector3f LegTip = B - Tb * ThighDirection;
                const float Distance = T * (Ta + Tb) - Ta;
                const float HalfWidth = FMath::Min(.45f * FMath::Min(Ta, Tb), FMath::Max(.003f, .12f * FrontDepth));
                FVector3f Joined;
                if (Distance <= -HalfWidth) Joined = BodyTip + Distance * PelvisDirection;
                else if (Distance >= HalfWidth) Joined = LegTip + Distance * ThighDirection;
                else
                {
                    const float Fraction = .5f + .5f * Distance / HalfWidth;
                    const FVector3f Middle = .5f * (BodyTip + LegTip);
                    Joined = FMath::Lerp(FMath::Lerp(BodyTip - HalfWidth * PelvisDirection, Middle, Fraction),
                        FMath::Lerp(Middle, LegTip + HalfWidth * ThighDirection, Fraction), Fraction);
                }
                Fold = FMath::Lerp(Target, Joined, LocalWeight);
            }
            const float Forward = FVector3f::DotProduct(Fold - Position, BodyForward);
            const float Support = FVector3f::DotProduct(Target - Position, BodyForward);
            const float Up = FVector3f::DotProduct(Fold - Position, BodyUp);
            const float ShortTravel = FMath::Clamp(FVector3f::DotProduct(Target - Position, BodyUp), -.010f, .010f);
            const float Slide = .010f + .40f * FrontDepth;
            const float ExtraSlide = FMath::Clamp(FMath::Clamp(Up, -Slide, Slide) - ShortTravel, -.018f, .018f);
            Position += Strength * Band * ((Support + FMath::Clamp(Forward - Support, 0.f, .012f)) * BodyForward +
                (ShortTravel + LocalWeight * ExtraSlide) * BodyUp);
        }
        // The free proximal shaft follows its own rest cross section. The subsequent
        // skin-to-skin contact pass accounts for actual contact with the abdomen.
        const FVector3f Radial = Radius.GetSafeNormal();
        const FVector3f Outward = ThighRotation.RotateVector(Radial);
        const float PosedAlong = FVector3f::DotProduct(Position - ThighHead, ThighDirection);
        const float Error = FVector3f::DotProduct(Leg - Position, Outward);
        const float Width = FMath::SmoothStep(.015f, .070f, Along) * (1.f - FMath::SmoothStep(.24f, .34f, Along)) *
            FMath::SmoothStep(.30f, .80f, Radial.Y);
        // Outside direct contact carry only a share of the adjacent compressed thickness.
        // This avoids both raising the whole free shaft and pressing just the root inward.
        const float Shaft = FMath::SmoothStep(.055f, .135f, PosedAlong);
        const float LocalTravel = .016f * std::tanh(Error / .016f);
        Position += .62f * Strength * Width * Shaft * LocalTravel * Outward;
    }

    void BlendSegments(FVector3f Rest, EAnatomyTissue Tissue, FVector3f& Position) const
    {
        const float X = Rest.X * Side;
        if (X <= InnerStart || X >= .210f || Rest.Y <= -.039f || SegmentStrength <= 0.f) return;
        const float Region = FMath::SmoothStep(InnerStart, InnerEnd, X) * (1.f - FMath::SmoothStep(.167f, .210f, X)) *
            FMath::SmoothStep(-.039f, .035f, Rest.Y) * FMath::SmoothStep(.70f, .79f, Rest.Z) *
            (1.f - FMath::SmoothStep(1.045f, 1.12f, Rest.Z));
        const FVector3f Offset = Rest - RestHead;
        // The inguinal fold slopes upwards towards the outside of the pelvis.
        const float FoldHeight = RestHead.Z - .042f + .35f * (X - FMath::Abs(RestHead.X));
        const float FemurShare = 1.f - FMath::SmoothStep(FoldHeight - .160f, FoldHeight + .160f, Rest.Z);
        float Coupling = 1.f;
        if (Tissue != EAnatomyTissue::Skin && Tissue != EAnatomyTissue::Fat)
        {
            // Preserve the underlying attachment near the femur. More superficial tissue
            // shares the skin deformation while pelvic organs retain their own binding.
            const float Along = FMath::Max(0.f, FVector3f::DotProduct(Offset, RestAxis));
            const float Radius = (Offset - Along * RestAxis).Size();
            Coupling = FMath::SmoothStep(.023f, .063f, Radius);
            if (Tissue == EAnatomyTissue::Organ) Coupling *= .24f;
        }
        const FVector3f Body = PelvisHip + PelvisRotation.RotateVector(Offset);
        const FVector3f Leg = ThighHead + ThighRotation.RotateVector(Offset);
        Position = FMath::Lerp(Position, FMath::Lerp(Body, Leg, FemurShare), SegmentStrength * Region * Coupling);
    }

    void AdjustBinding(FVector3f Rest, FAnatomyBoneWeights& Binding) const
    {
        const float Lateral = Rest.X * Side;
        if ((FemurTransfer <= 0.f && DeepWallBinding <= 0.f) || Lateral <= .015f || Rest.Y <= -.015f) return;
        int32 PelvisSlot = INDEX_NONE;
        int32 ThighSlot = INDEX_NONE;
        for (int32 Slot = 0; Slot < 4 && Binding.Weights[Slot] > 0.f; ++Slot)
        {
            if (Binding.Bones[Slot] == PelvisIndex) PelvisSlot = Slot;
            if (Binding.Bones[Slot] == ThighIndex) ThighSlot = Slot;
        }
        if (PelvisSlot == INDEX_NONE || ThighSlot == INDEX_NONE) return;
        const float ThighWeight = Binding.Weights[ThighSlot];
        // Taper femoral support below the fold and let the lower abdominal wall
        // follow the pelvis above it. Both sides share the same flexion gate.
        const float Lower = FMath::SmoothStep(.012f, .065f, Rest.Y) * FMath::SmoothStep(.045f, .120f, Lateral) *
            (1.f - FMath::SmoothStep(.825f, .925f, Rest.Z)) * FMath::SmoothStep(.02f, .22f, ThighWeight);
        const float Upper = FMath::SmoothStep(-.015f, .050f, Rest.Y) * FMath::SmoothStep(.015f, .085f, Lateral) *
            FMath::SmoothStep(.870f, 1.025f, Rest.Z);
        const float Wall = FMath::SmoothStep(RestHead.Z + .030f, RestHead.Z + .090f, Rest.Z) *
            FMath::SmoothStep(-.015f, .050f, Rest.Y) * FMath::SmoothStep(.015f, .075f, Lateral) *
            (1.f - FMath::SmoothStep(.16f, .22f, Lateral));
        const float Transfer = FemurTransfer * Lower * Binding.Weights[PelvisSlot] -
            FMath::Min(.995f, PelvisTransfer * Upper + DeepWallBinding * Wall) * ThighWeight;
        Binding.Weights[PelvisSlot] -= Transfer;
        Binding.Weights[ThighSlot] += Transfer;
    }

    void Apply(FVector3f Rest, const FQuat4f& SkinRotation, FVector3f SkinPosition, FVector3f& Position) const
    {
        const FVector3f Offset = Rest - RestHead;
        const float Along = FVector3f::DotProduct(Offset, RestAxis);
        const float Lateral = Rest.X * Side;
        if (Along <= PelvisEnd || Lateral <= .060f) return;
        const FVector3f RestRadius = Offset - Along * RestAxis;

        if (PoseWeight > 0.f && Along < ThighEnd && Lateral > .075f && Rest.Y > -.080f && Rest.Y < .160f && Rest.Z > .725f)
        {
            const float Weight = .50f * PoseWeight * FMath::SmoothStep(PelvisEnd, PelvisEnd + EndBlend, Along) *
                (1.f - FMath::SmoothStep(ThighEnd - EndBlend, ThighEnd, Along)) *
                FMath::SmoothStep(.075f, .153f, Lateral) * FMath::SmoothStep(-.080f, -.032f, Rest.Y) *
                (1.f - FMath::SmoothStep(.075f, .160f, Rest.Y)) *
                FMath::SmoothStep(.725f, .751f, Rest.Z) * (1.f - FMath::SmoothStep(1.121f, 1.145f, Rest.Z));
            const float Alpha = (Along - PelvisEnd) / (ThighEnd - PelvisEnd);
            // Bend the longitudinal axis of the transition while carrying its existing radial offset with it.
            const FVector3f Center = FMath::CubicInterp(PelvisEnd * PelvisDirection, TangentLength * PelvisDirection,
                ThighEnd * ThighDirection, TangentLength * ThighDirection, Alpha);
            Position += Weight * (Center - SkinRotation.RotateVector(Along * RestAxis));
        }

        if (PoseWeight > 0.f && Along > PeakStart && Along < PeakEnd && Lateral > .090f && Rest.Z > .675f)
        {
            // Ease the front-outer thigh peak in the direction of its own cross-section.
            const FVector3f Radial = RestRadius.GetSafeNormal();
            const float Weight = PoseWeight * FMath::SmoothStep(.090f, .160f, Lateral) *
                FMath::SmoothStep(.67f, .995f, FVector3f::DotProduct(Radial, FrontOuter)) *
                FMath::SmoothStep(PeakStart, PeakCenter, Along) * (1.f - FMath::SmoothStep(PeakCenter, PeakEnd, Along));
            Position -= (.0015f * Weight) * SkinRotation.RotateVector(Radial);
        }

        if (FrontWeight <= 0.f) return;
        const FVector3f FromHead = SkinPosition - ThighHead;
        const FVector3f Radial = RestRadius.GetSafeNormal();
        if (Along > .015f && Along < .232f && Rest.Z > .675f)
        {
            const FVector3f PosedRadial = ThighRotation.RotateVector(Radial);
            const float Weight = FrontWeight * FMath::SmoothStep(.060f, .091f, Lateral);
            const float LostRadius = FMath::Max(0.f, RestRadius.Size() - FVector3f::DotProduct(FromHead, PosedRadial));
            const float Recovery = .20f * LostRadius * FMath::SmoothStep(.23f, .84f, Radial.Y) *
                FMath::SmoothStep(.015f, .074f, Along) * (1.f - FMath::SmoothStep(.150f, .215f, Along));
            const float Crest = .0025f * FMath::SmoothStep(.58f, .95f, FVector3f::DotProduct(Radial, FrontRadial)) *
                FMath::SmoothStep(.105f, .153f, Along) * (1.f - FMath::SmoothStep(.169f, .232f, Along));
            Position += (Weight * (Recovery - Crest)) * PosedRadial;
        }
    }
};

using FHipShapes = TArray<FHipShape, TInlineAllocator<2>>;

FHipShapes BuildHipShapes(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Posed)
{
    FHipShapes Shapes;
    const int32 Pelvis = Rig.Find(TEXT("pelvis"));
    if (Pelvis == INDEX_NONE) return Shapes;
    const FQuat4f PelvisRotation = Posed[Pelvis].Rotation;
    const FVector3f Forward = PelvisRotation.RotateVector(FVector3f::YAxisVector);
    const FVector3f Lateral = PelvisRotation.RotateVector(FVector3f::XAxisVector);
    const float DeepBendLimit = FMath::Cos(FMath::DegreesToRadians(102.f));
    const float FullCorrectionLimit = FMath::Cos(FMath::DegreesToRadians(86.f));
    const float FrontDeepBendLimit = FMath::Cos(FMath::DegreesToRadians(106.f));
    const float FrontFullCorrectionLimit = FMath::Cos(FMath::DegreesToRadians(93.f));
    for (const TCHAR* Joint : {TEXT("thigh_l"), TEXT("thigh_r")})
    {
        const int32 Index = Rig.Find(Joint);
        if (Index == INDEX_NONE) continue;
        const auto& Bone = Rig.Bones[Index];
        const FVector3f Axis = (Bone.Tail - Bone.Head).GetSafeNormal();
        const FVector3f Start = PelvisRotation.RotateVector(Axis);
        const FVector3f End = Posed[Index].Rotation.RotateVector(Axis);
        const FVector3f Delta = End - Start;
        const float Side = FMath::Sign(Bone.Head.X - Rig.Bones[Pelvis].Head.X);
        const float ForwardBend = FVector3f::DotProduct(Delta, Forward);
        const float SideBend = FVector3f::DotProduct(Delta, Lateral * Side);
        const float Alignment = FVector3f::DotProduct(Start, End);
        const float Flexion = FMath::SmoothStep(.10f, .30f, ForwardBend);
        const float Abduction = FMath::SmoothStep(.10f, .30f, SideBend);
        // The curved centerline has limited clearance when the two sides fold back on each other.
        const float BendWeight = FMath::SmoothStep(DeepBendLimit, FullCorrectionLimit, Alignment);
        const float PoseWeight = Flexion * Abduction * BendWeight;
        const float FrontWeight = FMath::SmoothStep(.35f, .90f, ForwardBend) * (1.f - FMath::SmoothStep(.30f, .52f, SideBend)) *
            FMath::SmoothStep(FrontDeepBendLimit, FrontFullCorrectionLimit, Alignment);
        // At deep flexion the front thigh approaches the abdominal wall.
        const float Angle = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Alignment, -1.f, 1.f)));
        const float FemurTransfer = .72f * FMath::SmoothStep(.35f, .85f, ForwardBend) *
            (1.f - FMath::SmoothStep(.30f, .50f, SideBend)) * (1.f - FMath::SmoothStep(74.f, 88.f, Angle));
        // Low flexion and deep flexion use different material regions. Above the
        // inguinal fold the pelvis carries the free wall even when the thigh is raised.
        const float PelvisTransfer = 1.03f * FemurTransfer * (1.f - FMath::SmoothStep(64.5f, 72.f, Angle));
        const float Contact = FMath::SmoothStep(68.f, 79.f, Angle);
        const float SegmentStrength = .80f * FMath::SmoothStep(.25f, .72f, ForwardBend) *
            (1.f - .55f * FMath::SmoothStep(75.f, 100.f, Angle));
        if (PoseWeight > 0.f || FrontWeight > 0.f || SegmentStrength > 0.f)
        {
            const FVector3f FrontOuter = FVector3f(.86f * Side, .50f, 0.f).GetSafeNormal();
            const FVector3f FrontRadial = FVector3f(.264f * Side, .950f, .164f).GetSafeNormal();
            Shapes.Add({Bone.Head, Axis, Start, End, FrontOuter, FrontRadial, Posed[Index].Head,
                Posed[Index].Rotation, Side, PoseWeight, FrontWeight, FemurTransfer, PelvisTransfer, Pelvis, Index,
                PelvisRotation, Posed[Pelvis].Head + PelvisRotation.RotateVector(Bone.Head - Rig.Bones[Pelvis].Head),
                SegmentStrength, .024f + Contact * .119f, .073f + Contact * .100f,
                Forward, PelvisRotation.RotateVector(FVector3f::ZAxisVector),
                (PelvisRotation.UnrotateVector(End) - Alignment * Axis).GetSafeNormal(),
                FMath::Sqrt(FMath::Max(0.f, 1.f - Alignment) / FMath::Max(.01f, 1.f + Alignment)),
                .80f * FMath::SmoothStep(.22f, .75f, ForwardBend) *
                    (1.f - FMath::SmoothStep(.40f, .78f, FMath::Abs(SideBend))),
                FMath::SmoothStep(64.f, 94.f, Angle) * FMath::SmoothStep(.25f, .72f, ForwardBend) *
                    (1.f - FMath::SmoothStep(.40f, .78f, FMath::Abs(SideBend)))});
        }
    }
    return Shapes;
}

struct FContact
{
    FVector3f Center, Normal;
    float Radius;
    float Depth;
    bool bSelf;
};

using FContacts = TArray<TArray<FContact, TInlineAllocator<4>>>;

FVector3f NormalizedOr(FVector3f Value, FVector3f Fallback)
{
    return Value.IsNearlyZero() ? Fallback : Value.GetSafeNormal();
}

struct FRoomHit
{
    FVector Point = FVector::ZeroVector;
    FVector Normal = FVector::ZeroVector;
    double DistanceSquared;
};

struct FContactSegment
{
    FVector Start, End;
};

FContactSegment ContactSegment(FVector3f Start, FVector3f Axis)
{
    return {FVector(Start + Axis * .23f), FVector(Start + Axis * .80f)};
}

void FindRoomContact(const anatomy_cut::PreparedMesh& Room, FVector Position, FRoomHit& Hit)
{
    if (Room.tree.empty()) return;
    const auto Search = [&](auto&& Self, uint32 NodeIndex) -> void
    {
        const auto& Node = Room.tree[NodeIndex];
        const auto& Bounds = Node.bounds;
        const FVector Min(Bounds.lo.x, -Bounds.hi.y, Bounds.lo.z);
        const FVector Max(Bounds.hi.x, -Bounds.lo.y, Bounds.hi.z);
        const FVector Closest(
            FMath::Clamp(Position.X, Min.X, Max.X), FMath::Clamp(Position.Y, Min.Y, Max.Y),
            FMath::Clamp(Position.Z, Min.Z, Max.Z));
        if (FVector::DistSquared(Position, Closest) >= Hit.DistanceSquared) return;
        if (Node.left != anatomy_cut::detail::missing)
        {
            Self(Self, Node.left);
            Self(Self, Node.right);
            return;
        }
        for (uint32 Index = Node.begin; Index < Node.end; ++Index)
        {
            const auto& Triangle = Room.mesh.triangles[Room.order[Index]];
            const auto& Vertices = Room.mesh.vertices;
            const FVector A = ToUnrealVector(Vertices[Triangle.indices[0]].position);
            const FVector B = ToUnrealVector(Vertices[Triangle.indices[1]].position);
            const FVector C = ToUnrealVector(Vertices[Triangle.indices[2]].position);
            const FVector Normal = FVector::CrossProduct(C - A, B - A).GetSafeNormal();
            // Only actual top and side faces can support tissue. Nearby rear faces do not compete.
            if (Normal.IsNearlyZero() || FVector::DotProduct(Position - A, Normal) < -.018) continue;
            const FVector Point = FMath::ClosestPointOnTriangleToPoint(Position, A, B, C);
            const double DistanceSquared = FVector::DistSquared(Position, Point);
            if (DistanceSquared < Hit.DistanceSquared) Hit = {Point, Normal, DistanceSquared};
        }
    };
    Search(Search, 0);
}

FContacts BuildContacts(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Bones,
    const FTransform& Body, const FAnatomyContactRoom* Room, bool bSelfContact)
{
    FContacts Result;
    Result.SetNum(Bones.Num());
    TArray<FContactSegment> RestSegments, PosedSegments;
    RestSegments.Reserve(Bones.Num());
    PosedSegments.Reserve(Bones.Num());
    for (int32 Index = 0; Index < Bones.Num(); ++Index)
    {
        const auto& Bone = Rig.Bones[Index];
        const auto& Posed = Bones[Index];
        const FVector3f Segment = Posed.Rotation.RotateVector(Bone.Tail - Bone.Head);
        RestSegments.Add(ContactSegment(Bone.Head, Bone.Tail - Bone.Head));
        PosedSegments.Add(ContactSegment(Posed.Head, Segment));
        if (Bone.Radius <= 0.f) continue;

        if (Room && !Room->IsEmpty())
        {
            for (const float Amount : {.23f, .50f, .77f})
            {
                const FVector Center = Body.TransformPosition(FVector(Posed.Head + Segment * Amount) * 100.) / 100.;
                const double Reach = Bone.Radius + ContactReach;
                FRoomHit Hit{FVector::ZeroVector, FVector::ZeroVector, Reach * Reach};
                for (const auto& Mesh : *Room) FindRoomContact(Mesh, Center, Hit);
                if (Hit.Normal.IsNearlyZero()) continue;
                const FVector3f Local(FVector(Body.InverseTransformPosition(Hit.Point * 100.)) * .01);
                const FVector3f Normal(Body.InverseTransformVectorNoScale(Hit.Normal));
                const float Depth = FMath::Clamp(Bone.Radius - float(FMath::Sqrt(Hit.DistanceSquared)), 0.f, MaxCompression);
                Result[Index].Add({Local, Normal, Bone.Radius * 1.28f + .012f, Depth, false});
            }
        }
    }
    if (!bSelfContact) return Result;
    for (int32 A = 0; A < Bones.Num(); ++A)
    {
        const auto& BoneA = Rig.Bones[A];
        if (BoneA.Radius <= 0.f) continue;
        for (int32 B = A + 1; B < Bones.Num(); ++B)
        {
            const auto& BoneB = Rig.Bones[B];
            if (BoneB.Radius <= 0.f) continue;
            const float Reach = BoneA.Radius + BoneB.Radius;
            FVector NearA, NearB, RestA, RestB;
            FMath::SegmentDistToSegmentSafe(RestSegments[A].Start, RestSegments[A].End,
                RestSegments[B].Start, RestSegments[B].End, RestA, RestB);
            FMath::SegmentDistToSegmentSafe(PosedSegments[A].Start, PosedSegments[A].End,
                PosedSegments[B].Start, PosedSegments[B].End, NearA, NearB);
            const float RestDistance = float(FVector::Dist(RestA, RestB));
            const float PosedDistance = float(FVector::Dist(NearA, NearB));
            // Neutral overlap belongs to the joint envelope. Only added overlap produces pressure.
            const float RestOverlap = FMath::Max(0.f, Reach - RestDistance);
            const float Depth = FMath::Clamp(Reach - PosedDistance - RestOverlap - .003f, 0.f, MaxCompression);
            if (Depth <= 0.f || PosedDistance <= .001f) continue;
            const FVector3f Direction = FVector3f(NearB - NearA) / PosedDistance;
            const FVector3f Contact = FVector3f(NearA) + Direction * (PosedDistance * BoneA.Radius / Reach);
            const float Width = FMath::Min(BoneA.Radius, BoneB.Radius) * .92f + .007f;
            Result[A].Add({Contact, -Direction, Width, Depth, true});
            Result[B].Add({Contact, Direction, Width, Depth, true});
        }
    }
    return Result;
}

float Softness(EAnatomyTissue Tissue)
{
    switch (Tissue)
    {
    case EAnatomyTissue::Skin: return 1.f;
    case EAnatomyTissue::Fat: return .93f;
    case EAnatomyTissue::Muscle: return .81f;
    case EAnatomyTissue::Organ: return .16f;
    case EAnatomyTissue::Conduit: return .27f;
    default: return 0.f;
    }
}

float ContactBulgeForRegion(const FString& Region)
{
    // Conservative fit to the rim displacement of the stable Chaos Flesh specimens.
    if (Region == TEXT("cranial")) return .173f;
    if (Region == TEXT("thoracic") || Region == TEXT("thoracolumbar")) return .244f;
    if (Region == TEXT("pelvis")) return .219f;
    if (Region.StartsWith(TEXT("thigh_")) || Region.StartsWith(TEXT("calf_"))) return .265f;
    return .23f;
}

void SeparateMedialBinding(FVector3f Rest, int32 Pelvis, int32 Left, int32 Right, FAnatomyBoneWeights& Binding)
{
    const float Lateral = FMath::Abs(Rest.X);
    if (Lateral < .012f || Lateral > .076f || Rest.Z < .735f || Rest.Z > 1.00f || Rest.Y < -.044f) return;
    const int32 Other = Rest.X < 0.f ? Left : Right;
    const int32 Own = Rest.X < 0.f ? Right : Left;
    if (Other == INDEX_NONE || Own == INDEX_NONE) return;
    int32 PelvisSlot = INDEX_NONE, OtherSlot = INDEX_NONE;
    float OwnWeight = 0.f;
    for (int32 Slot = 0; Slot < 4 && Binding.Weights[Slot] > 0.f; ++Slot)
    {
        const int32 Bone = Binding.Bones[Slot];
        if (Bone == Pelvis) PelvisSlot = Slot;
        if (Bone == Other) OtherSlot = Slot;
        if (Bone == Own) OwnWeight = Binding.Weights[Slot];
    }
    if (OtherSlot == INDEX_NONE || PelvisSlot == INDEX_NONE || OwnWeight <= 0.f) return;
    const float Weight = .98f * FMath::SmoothStep(.012f, .030f, Lateral) *
        FMath::SmoothStep(.735f, .79f, Rest.Z) * (1.f - FMath::SmoothStep(.925f, 1.00f, Rest.Z)) *
        FMath::SmoothStep(-.044f, .012f, Rest.Y) * FMath::SmoothStep(.10f, .35f, OwnWeight);
    const float Transfer = Weight * Binding.Weights[OtherSlot];
    Binding.Weights[OtherSlot] -= Transfer;
    Binding.Weights[PelvisSlot] += Transfer;
}

void PoseVertices(const anatomy_cut::Mesh& Mesh, const TArray<FAnatomyBoneWeights>& Weights,
    EAnatomyTissue Tissue, const FAnatomyRig& Rig,
    const TArray<FAnatomyPosedBone>& Bones, const TArray<FBoneDeformation>& Deformation,
    const FContacts& Contacts, const FAnatomyFlexionContacts& Flexion, const FHipShapes& HipShapes,
    bool bSoftTissuePressure,
    FAnatomyPosedVertices& Output, FBox3d* Bounds)
{
    Output.Positions.SetNumUninitialized(Weights.Num());
    Output.Normals.SetNumUninitialized(Weights.Num());
    if (Bounds) Output.SurfaceRotations.SetNumUninitialized(Weights.Num());
    const float Compliance = bSoftTissuePressure ? Softness(Tissue) : 0.f;
    const bool bBulge = Tissue == EAnatomyTissue::Muscle || Tissue == EAnatomyTissue::Fat || Tissue == EAnatomyTissue::Skin;
    const bool bShapeHip = !HipShapes.IsEmpty() && (Tissue == EAnatomyTissue::Skin || Tissue == EAnatomyTissue::Fat);
    const int32 Pelvis = Rig.Find(TEXT("pelvis")), LeftThigh = Rig.Find(TEXT("thigh_l")), RightThigh = Rig.Find(TEXT("thigh_r"));
    constexpr int32 VerticesPerBatch = 8192;
    const int32 BatchCount = FMath::DivideAndRoundUp(Weights.Num(), VerticesPerBatch);
    TArray<FBox3f, TInlineAllocator<16>> LocalBounds;
    if (Bounds) LocalBounds.Init(FBox3f(ForceInit), BatchCount);
    ParallelFor(BatchCount, [&](int32 Batch)
    {
        FBox3f BatchBounds(ForceInit);
        const int32 First = Batch * VerticesPerBatch;
        const int32 End = FMath::Min(First + VerticesPerBatch, Weights.Num());
        for (int32 Index = First; Index < End; ++Index)
        {
            const auto& Vertex = Mesh.vertices[Index];
            FAnatomyBoneWeights Binding = Weights[Index];
            const FVector3f Rest = AnatomyToPosePoint(Vertex.position);
            const FVector3f RestNormal = AnatomyToPosePoint(Vertex.normal);
            if (bBulge && Pelvis != INDEX_NONE) SeparateMedialBinding(Rest, Pelvis, LeftThigh, RightThigh, Binding);
            if ((bBulge || Tissue == EAnatomyTissue::Conduit) && Binding.Weights[1] > 0.f &&
                Rest.Z > .65f && Rest.Z < 1.155f)
            {
                for (const auto& Hip : HipShapes) Hip.AdjustBinding(Rest, Binding);
            }
            const auto& Primary = Deformation[Binding.Bones[0]];
            FQuat4f Rotation = Primary.Real;
            FVector3f Translation = Primary.Translation;
            if (Binding.Weights[1] > 0.f)
            {
                Rotation = Primary.Real * Binding.Weights[0];
                FQuat4f Dual = Primary.Dual * Binding.Weights[0];
                for (int32 Influence = 1; Influence < 4 && Binding.Weights[Influence] > 0.f; ++Influence)
                {
                    const auto& Bone = Deformation[Binding.Bones[Influence]];
                    const float SignedWeight = (Bone.Real | Primary.Real) < 0.f ? -Binding.Weights[Influence] : Binding.Weights[Influence];
                    Rotation = Rotation + Bone.Real * SignedWeight;
                    Dual = Dual + Bone.Dual * SignedWeight;
                }
                const float InverseLength = FMath::InvSqrt(Rotation.SizeSquared());
                Rotation = Rotation * InverseLength;
                const FQuat4f Offset = (Dual * InverseLength) * Rotation.Inverse();
                Translation = 2.f * FVector3f(Offset.X, Offset.Y, Offset.Z);
            }
            const FVector3f SkinPosition = Rotation.RotateVector(Rest) + Translation;
            FVector3f P = SkinPosition;
            FVector3f Normal = Rotation.RotateVector(RestNormal);

            if (Compliance > 0.f)
            {
                FVector3f Pressure = FVector3f::ZeroVector;
                for (int32 Influence = 0; Influence < 4 && Binding.Weights[Influence] > 0.f; ++Influence)
                {
                    const int32 BoneIndex = Binding.Bones[Influence];
                    const auto& Bone = Rig.Bones[BoneIndex];
                    const auto& Posed = Bones[BoneIndex];
                    const float Weight = Binding.Weights[Influence];
                    const auto& Shape = Deformation[BoneIndex];
                    if (bBulge && Shape.Bulge > 1.e-6f)
                    {
                        const FVector3f FromJoint = Rest - Bone.Head;
                        const float Along = FVector3f::DotProduct(FromJoint, Shape.RestAxis);
                        const FVector3f RestOut = FromJoint - FMath::Clamp(Along, 0.f, Shape.Length) * Shape.RestAxis;
                        const float NearJoint = FMath::Clamp(1.f - FMath::Abs(Along - Shape.Length * .30f) /
                            FMath::Max(.025f, Shape.Length * .48f), 0.f, 1.f);
                        P += Posed.Rotation.RotateVector(RestOut.GetSafeNormal()) * (Shape.Bulge * NearJoint * Compliance * Weight);
                    }
                    FVector3f Strongest = FVector3f::ZeroVector;
                    for (const auto& Contact : Contacts[BoneIndex])
                    {
                        const FVector3f Delta = P - Contact.Center;
                        const float Height = FVector3f::DotProduct(Delta, Contact.Normal);
                        const float Radial = (Delta - Height * Contact.Normal).Size() / Contact.Radius;
                        if (Radial >= 1.42f || Height > ContactReach || Height < -Contact.Radius * 1.8f) continue;
                        const float Core = 1.f - FMath::SmoothStep(.48f, 1.f, Radial);
                        const float Indent = FMath::Clamp(-Height, 0.f, MaxCompression);
                        const float Compression = Contact.bSelf ? FMath::Min(Indent, Contact.Depth) : Indent;
                        const FVector3f Tangent = (Delta - Height * Contact.Normal).GetSafeNormal();
                        const float Ring = FMath::SmoothStep(.43f, .81f, Radial) * (1.f - FMath::SmoothStep(.92f, 1.42f, Radial));
                        const float Gauge = FMath::Max(Compression, Contact.Depth * .32f);
                        const FVector3f Response = Contact.Normal * (Compression * Core) + Tangent * (Gauge * Ring * Shape.ContactBulge);
                        if (Response.SizeSquared() > Strongest.SizeSquared()) Strongest = Response;
                        if (Tissue != EAnatomyTissue::Skin || !Bounds)
                            Normal += Contact.Normal * (Core * Compression * Compliance * Weight * 11.f);
                    }
                    Pressure += Strongest * Weight;
                }
                P += Pressure * Compliance;
            }
            if (bBulge) ApplyAnatomyFlexionContacts(Flexion, Binding, P);
            if (bShapeHip && Rest.Z > .675f && Rest.Z < 1.145f)
                for (const auto& Hip : HipShapes) Hip.Apply(Rest, Rotation, SkinPosition, P);
            if (Tissue != EAnatomyTissue::Rigid && Rest.Z > .61f && Rest.Z < 1.27f)
            {
                for (const auto& Hip : HipShapes)
                {
                    Hip.BlendSegments(Rest, Tissue, P);
                    Hip.SupportAnteriorFold(Rest, Tissue, P);
                }
            }
            Output.Positions[Index] = P;
            Output.Normals[Index] = NormalizedOr(Normal, RestNormal);
            if (Bounds)
            {
                BatchBounds += FVector3f(P.X, -P.Y, P.Z);
                Output.SurfaceRotations[Index] = Rotation;
            }
        }
        if (Bounds) LocalBounds[Batch] = BatchBounds;
    });
    if (Bounds)
        for (const auto& Local : LocalBounds)
            if (Local.IsValid) *Bounds += FBox3d(FVector(Local.Min), FVector(Local.Max));
}

anatomy_cut::PreparedMesh RefitMesh(const anatomy_cut::PreparedMesh& Rest, const FAnatomyPosedVertices& Vertices)
{
    anatomy_cut::PreparedMesh Result = Rest;
    for (int32 Index = 0; Index < Vertices.Positions.Num(); ++Index)
    {
        const auto& P = Vertices.Positions[Index];
        const auto& N = Vertices.Normals[Index];
        Result.mesh.vertices[Index].position = {P.X, -P.Y, P.Z};
        Result.mesh.vertices[Index].normal = {N.X, -N.Y, N.Z};
    }
    for (size_t Index = Result.tree.size(); Index > 0; --Index)
    {
        auto& Node = Result.tree[Index - 1];
        anatomy_cut::detail::Bounds Bounds;
        if (Node.left != anatomy_cut::detail::missing)
        {
            for (const uint32 Child : {Node.left, Node.right})
            {
                Bounds.AddPoint(Result.tree[Child].bounds.lo);
                Bounds.AddPoint(Result.tree[Child].bounds.hi);
            }
        }
        else
        {
            for (uint32 Location = Node.begin; Location < Node.end; ++Location)
                for (const uint32 Vertex : Result.mesh.triangles[Result.order[Location]].indices)
                    Bounds.AddPoint(Result.mesh.vertices[Vertex].position);
        }
        Node.bounds = Bounds;
    }
    Result.principal_axis = anatomy_cut::detail::EstimateMajorAxis(Result.mesh.vertices);
    return Result;
}
}

FVector3f AnatomyToPosePoint(anatomy_cut::Vec3 Point)
{
    return FVector3f(float(Point.x), -float(Point.y), float(Point.z));
}

FText FAnatomyRigBone::Label() const
{
    const bool bLeft = Id.EndsWith(TEXT("_l"));
    const bool bRight = Id.EndsWith(TEXT("_r"));
    const FString Name = bLeft || bRight ? Id.LeftChop(2) : Id;
    static const TMap<FString, FString> Names{
        {TEXT("root"), TEXT("全身")}, {TEXT("pelvis"), TEXT("骨盆")}, {TEXT("spine"), TEXT("腰椎")}, {TEXT("chest"), TEXT("胸椎")},
        {TEXT("spine_02"), TEXT("胸腰交界")}, {TEXT("eye"), TEXT("眼球")},
        {TEXT("neck"), TEXT("颈部")}, {TEXT("head"), TEXT("头部")}, {TEXT("jaw"), TEXT("下颌")},
        {TEXT("clavicle"), TEXT("锁骨")}, {TEXT("scapula"), TEXT("肩胛")},
        {TEXT("upperarm"), TEXT("肩关节")}, {TEXT("forearm"), TEXT("肘关节")}, {TEXT("hand"), TEXT("手腕")},
        {TEXT("thigh"), TEXT("髋关节")}, {TEXT("calf"), TEXT("膝关节")}, {TEXT("foot"), TEXT("脚踝")},
        {TEXT("toe"), TEXT("脚趾")}};
    const FString Side = bLeft ? TEXT("左") : bRight ? TEXT("右") : TEXT("");
    if (const auto* Label = Names.Find(Name)) return FText::FromString(Tr(Side) + Tr(*Label));
    if (const TCHAR* Finger = FingerName(Name))
    {
        const bool bThumb = Name.StartsWith(TEXT("thumb_"));
        const TCHAR* Joint = Name.EndsWith(TEXT("_01")) ? (bThumb ? TEXT("腕掌关节") : TEXT("掌指关节")) :
            Name.EndsWith(TEXT("_02")) ? (bThumb ? TEXT("掌指关节") : TEXT("近端指间关节")) :
            bThumb ? TEXT("指间关节") : TEXT("远端指间关节");
        return FText::FromString(Tr(Side) + Tr(Finger) + TEXT(" · ") + Tr(Joint));
    }
    if (Name.StartsWith(TEXT("vertebra_"))) return FText::FromString(Tr(TEXT("躯干椎骨 ")) + Name.Right(2));
    if (Name.StartsWith(TEXT("cervical_"))) return FText::FromString(Tr(TEXT("颈段椎骨 ")) + Name.Right(2));
    return FText::FromString(Tr(Side) + Name);
}

int32 FAnatomyRig::Find(const FString& Id) const
{
    const int32* Index = BoneIndices.Find(Id);
    return Index ? *Index : INDEX_NONE;
}

bool FAnatomyRig::Load(const FAnatomyData& Data, const TArray<FCutPartData>& Geometry, FString& Error)
{
    FString Json;
    TSharedPtr<FJsonObject> Root;
    int32 Version = 0;
    const TArray<TSharedPtr<FJsonValue>>* BoneRows = nullptr;
    const TSharedPtr<FJsonObject>* PartRows = nullptr;
    if (!FFileHelper::LoadFileToString(Json, *FPaths::Combine(Data.Root, TEXT("pose/rig.json"))) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Json), Root) || !Root ||
        !Root->TryGetNumberField(TEXT("version"), Version) || Version != 1 ||
        !Root->TryGetArrayField(TEXT("bones"), BoneRows) || BoneRows->IsEmpty() || BoneRows->Num() > 512 ||
        !Root->TryGetObjectField(TEXT("parts"), PartRows))
    {
        Error = TEXT("人体绑定数据无法读取");
        return false;
    }
    for (const auto& Row : *BoneRows)
    {
        const auto BoneObject = Row->AsObject();
        FAnatomyRigBone Bone;
        if (!BoneObject || !BoneObject->TryGetStringField(TEXT("id"), Bone.Id) || Bone.Id.IsEmpty() ||
            BoneIndices.Contains(Bone.Id) || !BoneObject->TryGetNumberField(TEXT("parent"), Bone.Parent) ||
            Bone.Parent < INDEX_NONE || Bone.Parent >= Bones.Num())
        {
            Error = TEXT("人体绑定的关节层级无效");
            return false;
        }
        BoneObject->TryGetStringField(TEXT("region"), Bone.Region);
        Bone.Head = ReadPoint(*BoneObject, TEXT("head"));
        Bone.Tail = ReadPoint(*BoneObject, TEXT("tail"));
        if (Bone.Head.ContainsNaN() || Bone.Tail.ContainsNaN() || FVector3f::DistSquared(Bone.Head, Bone.Tail) < FMath::Square(MinBoneLength))
        {
            Error = FString::Printf(TEXT("绑定关节坐标无效：%s"), *Bone.Id);
            return false;
        }
        Bone.Radius = CapsuleRadius(Bone.Id, FVector3f::Dist(Bone.Head, Bone.Tail));
        SetJointLimits(Bone);
        if (!Bone.Hinge.IsNearlyZero() && BoneObject->HasField(TEXT("hinge_axis")))
        {
            const auto Landmarked = ReadPoint(*BoneObject, TEXT("hinge_axis")).GetSafeNormal();
            if (!Landmarked.ContainsNaN() && !Landmarked.IsNearlyZero())
                Bone.Hinge = FVector3f::DotProduct(Landmarked, Bone.Hinge) >= 0.f ? Landmarked : -Landmarked;
        }
        BoneIndices.Add(Bone.Id, Bones.Num());
        Bones.Add(MoveTemp(Bone));
    }
    Parts.Reserve(Data.Parts.Num());
    const int32 Neck = Find(TEXT("neck")), Head = Find(TEXT("head")), Jaw = Find(TEXT("jaw"));
    for (int32 Index = 0; Index < Data.Parts.Num(); ++Index)
    {
        const auto& Part = Data.Parts[Index];
        const auto& Source = Geometry[Index];
        const TSharedPtr<FJsonObject>* Object = nullptr;
        FString Mode, WeightPath, VolumePath;
        auto& Binding = Parts.AddDefaulted_GetRef();
        if (!(*PartRows)->TryGetObjectField(Part.Id, Object) ||
            !(*Object)->TryGetStringField(TEXT("weights"), WeightPath) ||
            !ReadWeights(Data.Root, WeightPath, Source.Exterior.mesh.vertices.size(), Bones.Num(), Binding.Surface) ||
            (Source.Volume && (!(*Object)->TryGetStringField(TEXT("volume_weights"), VolumePath) ||
                !ReadWeights(Data.Root, VolumePath, Source.Volume->mesh.vertices.size(), Bones.Num(), Binding.Volume))))
        {
            Error = FString::Printf(TEXT("解剖部件与绑定权重不匹配：%s"), *Part.Id);
            return false;
        }
        (*Object)->TryGetStringField(TEXT("mode"), Mode);
        Binding.Tissue = Part.Kind == TEXT("marrow") ? EAnatomyTissue::Rigid :
            Part.Layer == TEXT("breast_fat") ? EAnatomyTissue::Fat : TissueFor(Mode);
        if (Part.Kind == TEXT("skin")) SkinPart = Index;
        if (Binding.Tissue != EAnatomyTissue::Rigid && Neck != INDEX_NONE && Head != INDEX_NONE && Jaw != INDEX_NONE)
        {
            const bool bExterior = Binding.Tissue == EAnatomyTissue::Skin || Binding.Tissue == EAnatomyTissue::Fat;
            BindThroat(Source.Exterior.mesh, Binding.Surface, Neck, Head, Jaw, bExterior);
            if (Source.Volume) BindThroat(Source.Volume->mesh, Binding.Volume, Neck, Head, Jaw, bExterior);
        }
    }
    if (Geometry.IsValidIndex(SkinPart))
    {
        SkinNormals.Build(Geometry[SkinPart].Exterior.mesh);
        SkinSupport.Build(*this, Geometry);
    }
    return true;
}

FQuat4f ClampAnatomyJoint(const FAnatomyRigBone& Bone, FQuat4f Rotation)
{
    Rotation.Normalize();
    if (Rotation.W < 0.f) Rotation = Rotation * -1.f;
    if (!Bone.Hinge.IsNearlyZero())
    {
        const float Projection = FVector3f::DotProduct(FVector3f(Rotation.X, Rotation.Y, Rotation.Z), Bone.Hinge);
        const float Twist = FMath::RadiansToDegrees(2.f * FMath::Atan2(Projection, Rotation.W));
        if (Bone.Id.StartsWith(TEXT("forearm")))
        {
            // The elbow bends around its hinge; pronation remains allowed along the forearm.
            FQuat4f Swing, Roll;
            const FVector3f Axis = (Bone.Tail - Bone.Head).GetSafeNormal();
            Rotation.ToSwingTwist(Axis, Swing, Roll);
            return FQuat4f(Bone.Hinge, FMath::DegreesToRadians(FMath::Clamp(Twist, Bone.MinAngle, Bone.MaxAngle))) * Roll;
        }
        return FQuat4f(Bone.Hinge, FMath::DegreesToRadians(FMath::Clamp(Twist, Bone.MinAngle, Bone.MaxAngle)));
    }
    const float Angle = Rotation.GetAngle();
    const float Limit = FMath::DegreesToRadians(Bone.MaxAngle);
    return Angle <= Limit ? Rotation : FQuat4f(Rotation.GetRotationAxis(), Limit);
}

TArray<FAnatomyPosedBone> AnatomyForwardKinematics(const FAnatomyRig& Rig, const FAnatomyPose& Pose)
{
    TArray<FAnatomyPosedBone> Result;
    Result.Reserve(Rig.Bones.Num());
    const int32 Neck = Rig.Find(TEXT("neck")), Head = Rig.Find(TEXT("head"));
    FQuat4f SharedPitch = FQuat4f::Identity;
    if (Neck != INDEX_NONE && Head != INDEX_NONE && Rig.Bones[Head].Parent == Neck)
    {
        const auto& Q = Pose.Rotations[Head];
        const float Tilt = FMath::UnwindRadians(2.f * FMath::Atan2(Q.X, Q.W));
        SharedPitch = FQuat4f(FVector3f::XAxisVector, .5f * Tilt);
    }
    for (int32 Index = 0; Index < Rig.Bones.Num(); ++Index)
    {
        const auto& Bone = Rig.Bones[Index];
        auto Delta = Pose.Rotations[Index];
        if (Index == Neck) Delta = Delta * SharedPitch;
        if (Index == Head) Delta = SharedPitch.Inverse() * Delta;
        FAnatomyPosedBone Posed{Bone.Head + Pose.Translation, Delta};
        if (Bone.Parent != INDEX_NONE)
        {
            const auto& Parent = Result[Bone.Parent];
            FQuat4f Attachment = Parent.Rotation;
            const int32 Grandparent = Rig.Bones[Bone.Parent].Parent;
            if (Bone.Parent == Neck && Head != INDEX_NONE && Bone.Id.StartsWith(TEXT("cervical_")))
            {
                const auto& Base = Rig.Bones[Neck].Head;
                const float Height = FMath::Max(MinBoneLength, Rig.Bones[Head].Head.Z - Base.Z);
                const float Level = FMath::Clamp((Bone.Head.Z - Base.Z) / Height, 0.f, 1.f);
                const auto BaseRotation = Parent.Rotation * SharedPitch.Inverse();
                Attachment = BaseRotation * FQuat4f::Slerp(FQuat4f::Identity, SharedPitch, Level);
                // Orientation advances faster than displacement along a bending column.
                Delta = FQuat4f::Slerp(FQuat4f::Identity, SharedPitch, Level) * Delta;
            }
            if (Grandparent != INDEX_NONE && Bone.Id.StartsWith(TEXT("patella_")))
            {
                // The kneecap tracks between the femur and tibia as the knee bends.
                Attachment = FQuat4f::Slerp(Result[Grandparent].Rotation, Parent.Rotation, .55f);
            }
            Posed.Head = Parent.Head + Attachment.RotateVector(Bone.Head - Rig.Bones[Bone.Parent].Head);
            Posed.Rotation = (Attachment * Delta).GetNormalized();
        }
        Result.Add(Posed);
    }
    return Result;
}

void SetAnatomyLimbTarget(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 EndBone, FVector3f Goal)
{
    if (!Rig.Bones.IsValidIndex(EndBone)) return;
    int32 Joint = Rig.Bones[EndBone].Parent;
    if (Joint == INDEX_NONE) return;
    if (Rig.Bones[Joint].Id.Contains(TEXT("_twist_"))) Joint = Rig.Bones[Joint].Parent;
    if (Joint == INDEX_NONE) return;
    const int32 Root = Rig.Bones[Joint].Parent;
    if (Root == INDEX_NONE) return;
    const auto Bones = AnatomyForwardKinematics(Rig, Pose);
    const auto& RootBone = Rig.Bones[Root];
    const auto& JointBone = Rig.Bones[Joint];
    const FVector3f RootPoint = Bones[Root].Head;
    if (Goal.Equals(Bones[EndBone].Head, .0003f)) return;
    const FVector3f UpperRest = JointBone.Head - RootBone.Head;
    const FVector3f LowerRest = Rig.Bones[EndBone].Head - JointBone.Head;
    const float UpperLength = UpperRest.Size(), LowerLength = LowerRest.Size();
    if (UpperLength < MinBoneLength || LowerLength < MinBoneLength) return;
    const FVector3f Direction = NormalizedOr(Goal - RootPoint, (Bones[EndBone].Head - RootPoint).GetSafeNormal());
    const float Distance = FMath::Clamp(FVector3f::Dist(Goal, RootPoint), FMath::Abs(UpperLength - LowerLength) + .001f,
        UpperLength + LowerLength - .0002f);
    const FVector3f Hinge = JointBone.Hinge.IsNearlyZero() ? FVector3f::XAxisVector : JointBone.Hinge;
    const FVector3f LowerParallel = FVector3f::DotProduct(LowerRest, Hinge) * Hinge;
    const float A = FVector3f::DotProduct(UpperRest, LowerRest - LowerParallel);
    const float B = FVector3f::DotProduct(UpperRest, FVector3f::CrossProduct(Hinge, LowerRest));
    const float C = FVector3f::DotProduct(UpperRest, LowerParallel);
    const float Coefficient = FMath::Sqrt(A * A + B * B);
    if (Coefficient < UE_SMALL_NUMBER) return;
    const float DesiredDot = (FMath::Square(Distance) - UpperLength * UpperLength - LowerLength * LowerLength) * .5f;
    const float Phase = FMath::Atan2(B, A);
    const float Delta = FMath::Acos(FMath::Clamp((DesiredDot - C) / Coefficient, -1.f, 1.f));
    const auto Angle = [&](float Sign) {
        return FMath::Clamp(FMath::UnwindDegrees(FMath::RadiansToDegrees(Phase + Sign * Delta)),
            JointBone.MinAngle, JointBone.MaxAngle);
    };
    const float First = Angle(1.f), Second = Angle(-1.f);
    const auto Error = [&](float Degrees) {
        const auto Rotation = FQuat4f(Hinge, FMath::DegreesToRadians(Degrees));
        return FMath::Abs(FVector3f::DotProduct(UpperRest, Rotation.RotateVector(LowerRest)) - DesiredDot);
    };
    const float BendAngle = Error(First) <= Error(Second) ? First : Second;
    const FQuat4f Flexion(Hinge, FMath::DegreesToRadians(BendAngle));
    const FVector3f LocalGoal = UpperRest + Flexion.RotateVector(LowerRest);
    const FVector3f Preferred = JointBone.Id.StartsWith(TEXT("calf")) ? FVector3f::YAxisVector : -FVector3f::ZAxisVector;
    const FVector3f ExistingBend = FVector3f::VectorPlaneProject(Bones[Joint].Head - RootPoint, Direction);
    const FVector3f Bend = NormalizedOr(ExistingBend, NormalizedOr(FVector3f::VectorPlaneProject(Preferred, Direction),
        FVector3f::CrossProduct(Direction, FVector3f::XAxisVector).GetSafeNormal()));
    const FQuat4f ParentRotation = RootBone.Parent != INDEX_NONE ? Bones[RootBone.Parent].Rotation : FQuat4f::Identity;
    const FQuat4f Align = FQuat4f::FindBetweenNormals(LocalGoal.GetSafeNormal(), Direction);
    const FVector3f CurrentBend = NormalizedOr(FVector3f::VectorPlaneProject(Align.RotateVector(UpperRest), Direction), Bend);
    const float Roll = FMath::Atan2(FVector3f::DotProduct(FVector3f::CrossProduct(CurrentBend, Bend), Direction),
        FVector3f::DotProduct(CurrentBend, Bend));
    const FQuat4f UpperRotation = (FQuat4f(Direction, Roll) * Align).GetNormalized();
    Pose.Rotations[Root] = ClampAnatomyJoint(RootBone, ParentRotation.Inverse() * UpperRotation);
    Pose.Rotations[Joint] = Flexion;
    Pose.bNeutral = false;
}

int32 AnatomyLimbPoleEndpoint(const FAnatomyRig& Rig, int32 Joint)
{
    if (!Rig.Bones.IsValidIndex(Joint)) return INDEX_NONE;
    const FString& Id = Rig.Bones[Joint].Id;
    if (Id == TEXT("calf_l")) return Rig.Find(TEXT("foot_l"));
    if (Id == TEXT("calf_r")) return Rig.Find(TEXT("foot_r"));
    if (Id == TEXT("forearm_l")) return Rig.Find(TEXT("hand_l"));
    if (Id == TEXT("forearm_r")) return Rig.Find(TEXT("hand_r"));
    return INDEX_NONE;
}

bool SetAnatomyLimbPole(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 Joint, int32 End, FVector3f Goal)
{
    const int32 Upper = Rig.Bones[Joint].Parent;
    if (Upper == INDEX_NONE || !Rig.Bones.IsValidIndex(End)) return false;
    const auto Bones = AnatomyForwardKinematics(Rig, Pose);
    const FVector3f Root = Bones[Upper].Head;
    const FVector3f Axis = (Bones[End].Head - Root).GetSafeNormal();
    const FVector3f Initial = FVector3f::VectorPlaneProject(Bones[Joint].Head - Root, Axis).GetSafeNormal();
    const FVector3f Target = FVector3f::VectorPlaneProject(Goal - Root, Axis).GetSafeNormal();
    if (Axis.IsNearlyZero() || Initial.IsNearlyZero() || Target.IsNearlyZero()) return false;
    const float Angle = FMath::Atan2(FVector3f::DotProduct(Axis, FVector3f::CrossProduct(Initial, Target)),
        FVector3f::DotProduct(Initial, Target));
    const auto& UpperSpec = Rig.Bones[Upper];
    const FQuat4f Frame = UpperSpec.Parent != INDEX_NONE ? Bones[UpperSpec.Parent].Rotation : FQuat4f::Identity;
    const FQuat4f WorldTurn(Axis, Angle);
    const auto UpperRotation = ClampAnatomyJoint(UpperSpec, Frame.Inverse() * WorldTurn * Bones[Upper].Rotation);
    const auto& EndSpec = Rig.Bones[End];
    const auto EndRotation = ClampAnatomyJoint(EndSpec,
        (WorldTurn * Bones[EndSpec.Parent].Rotation).Inverse() * Bones[End].Rotation);

    FAnatomyPose Adjusted = Pose;
    Adjusted.Rotations[Upper] = UpperRotation;
    Adjusted.Rotations[End] = EndRotation;
    const auto Updated = AnatomyForwardKinematics(Rig, Adjusted);
    // If the shoulder/hip or wrist/ankle range prevents the pin, keep the last valid pose.
    if (!Updated[End].Head.Equals(Bones[End].Head, .0004f) ||
        !Updated[End].Rotation.Equals(Bones[End].Rotation, .0015f)) return false;
    Adjusted.bNeutral = false;
    Pose = MoveTemp(Adjusted);
    return true;
}

void SetAnatomyPoseRotation(const FAnatomyRig& Rig, FAnatomyPose& Pose, int32 Joint, FQuat4f Rotation)
{
    if (Rig.Bones[Joint].Parent == INDEX_NONE)
    {
        const int32 Pelvis = Rig.Find(TEXT("pelvis"));
        if (Pelvis != INDEX_NONE)
        {
            const FVector3f Anchor = Rig.Bones[Pelvis].Head - Rig.Bones[Joint].Head;
            Pose.Translation += Pose.Rotations[Joint].RotateVector(Anchor) - Rotation.RotateVector(Anchor);
        }
    }
    Pose.Rotations[Joint] = Rotation;
    Pose.bNeutral = false;
}

FAnatomyPoseFrame EvaluateAnatomyPose(const FAnatomyRig& Rig, const TArray<FCutPartData>& Geometry,
    const FAnatomyPose& Pose, const FTransform& Body, const FAnatomyContactRoom* Room, int64 Revision,
    const TBitArray<>* PreviewParts, bool bSelfContact, bool bSoftTissuePressure)
{
    const double Start = FPlatformTime::Seconds();
    FAnatomyPoseFrame Frame;
    Frame.Revision = Revision;
    Frame.bPreview = PreviewParts != nullptr;
    Frame.Bones = AnatomyForwardKinematics(Rig, Pose);
    Frame.Parts.SetNum(Geometry.Num());
    TArray<FBoneDeformation> Deformation;
    Deformation.Reserve(Rig.Bones.Num());
    for (int32 Index = 0; Index < Rig.Bones.Num(); ++Index)
    {
        const auto& Bone = Frame.Bones[Index];
        const auto& Reference = Rig.Bones[Index];
        const FVector3f Translation = Bone.Head - Bone.Rotation.RotateVector(Reference.Head);
        const FVector3f Axis = Reference.Tail - Reference.Head;
        const float Bend = FMath::Min(.95f, 1.f - FMath::Abs(Pose.Rotations[Index].W));
        const float ContactBulge = ContactBulgeForRegion(Reference.Region);
        Deformation.Add({Bone.Rotation, (FQuat4f(Translation.X, Translation.Y, Translation.Z, 0.f) * Bone.Rotation) * .5f,
            Translation, Axis.GetSafeNormal(), Axis.Size(), FMath::Min(.010f, Reference.Radius * .11f) * 2.f * Bend, ContactBulge});
    }
    FContacts Contacts;
    if (!bSoftTissuePressure || Pose.bNeutral) Contacts.SetNum(Rig.Bones.Num());
    else Contacts = BuildContacts(Rig, Frame.Bones, Body, Room, bSelfContact);
    const auto Flexion = bSoftTissuePressure && !Pose.bNeutral && bSelfContact
        ? BuildAnatomyFlexionContacts(Rig, Frame.Bones) : FAnatomyFlexionContacts{};
    const auto HipShapes = Pose.bNeutral ? FHipShapes{} : BuildHipShapes(Rig, Frame.Bones);
    ParallelFor(Geometry.Num(), [&](int32 Index)
    {
        const auto& Part = Geometry[Index];
        const auto& Binding = Rig.Parts[Index];
        auto& Result = Frame.Parts[Index];
        if (PreviewParts && !(*PreviewParts)[Index])
        {
            Result.Bounds = Part.Bounds;
            return;
        }
        PoseVertices(Part.Exterior.mesh, Binding.Surface, Binding.Tissue, Rig, Frame.Bones,
            Deformation, Contacts, Flexion, HipShapes, bSoftTissuePressure, Result.Surface, &Result.Bounds);
        if (Part.Volume && !PreviewParts)
            PoseVertices(Part.Volume->mesh, Binding.Volume, Binding.Tissue, Rig, Frame.Bones,
                Deformation, Contacts, Flexion, HipShapes, bSoftTissuePressure, Result.Volume, nullptr);
    });
    if (!Pose.bNeutral && Frame.Parts.IsValidIndex(Rig.SkinPart))
    {
        Rig.SkinSupport.Apply(Rig, Geometry[Rig.SkinPart].Exterior, Frame, bSoftTissuePressure && bSelfContact);
        Rig.SkinNormals.Update(Geometry[Rig.SkinPart].Exterior.mesh, Frame.Parts[Rig.SkinPart].Surface);
    }
    Frame.EvaluationMs = 1000. * (FPlatformTime::Seconds() - Start);
    return Frame;
}

TSharedRef<TArray<FCutPartData>, ESPMode::ThreadSafe> MakePosedAnatomyRepository(
    const TArray<FCutPartData>& Rest, const FAnatomyPoseFrame& Pose)
{
    auto Result = MakeShared<TArray<FCutPartData>, ESPMode::ThreadSafe>();
    Result->SetNum(Rest.Num());
    ParallelFor(Rest.Num(), [&](int32 Index)
    {
        const auto& Source = Rest[Index];
        auto& Part = (*Result)[Index];
        Part.Kind = Source.Kind;
        Part.Layer = Source.Layer;
        Part.bMuscle = Source.bMuscle;
        Part.Bounds = Pose.Parts[Index].Bounds;
        Part.Exterior = RefitMesh(Source.Exterior, Pose.Parts[Index].Surface);
        if (Source.Volume)
            Part.Volume = MakeUnique<anatomy_cut::PreparedMesh>(RefitMesh(*Source.Volume, Pose.Parts[Index].Volume));
    });
    return Result;
}

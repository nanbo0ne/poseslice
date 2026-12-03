#pragma once

#include "AnatomyPoseRig.h"

struct FAnatomyFlexionContact
{
    int32 Proximal = INDEX_NONE;
    int32 ProximalTwist = INDEX_NONE;
    int32 Distal = INDEX_NONE;
    int32 DistalTwist = INDEX_NONE;
    FVector3f Pivot = FVector3f::ZeroVector;
    FVector3f Normal = FVector3f::ZeroVector;
    float Strength = 0.f;
    float MaxCompression = 0.f;
    float ContactClearance = 0.001f;
    float BlendWeight = 0.44f;
    float PressureRamp = 0.f;

    void Apply(const FAnatomyBoneWeights& Binding, FVector3f& Position) const
    {
        float Membership = 0.f;
        for (int32 Slot = 0; Slot < 4 && Binding.Weights[Slot] > 0.f; ++Slot)
        {
            const int32 Bone = Binding.Bones[Slot];
            if (Bone == Proximal || Bone == ProximalTwist) Membership += Binding.Weights[Slot];
            else if (Bone == Distal || Bone == DistalTwist) Membership -= Binding.Weights[Slot];
        }
        if (FMath::IsNearlyZero(Membership)) return;
        const float Side = FMath::Sign(Membership);
        const float Clearance = Side * FVector3f::DotProduct(Position - Pivot, Normal);
        const float Compression = FMath::Clamp(ContactClearance - Clearance, 0.f, MaxCompression);
        // The joint crease blends both limb segments and has no sharp step in pressure.
        const float Envelope = FMath::SmoothStep(0.f, BlendWeight, FMath::Abs(Membership));
        // Ease into contact so the knee folds into the surrounding skin instead of forming a sharp ridge.
        const float Pressure = PressureRamp > 0.f ? Compression * FMath::SmoothStep(0.f, PressureRamp, Compression) : Compression;
        Position += Normal * (Side * Pressure * Envelope * Strength);
    }
};

using FAnatomyFlexionContacts = TArray<FAnatomyFlexionContact, TInlineAllocator<4>>;

FAnatomyFlexionContacts BuildAnatomyFlexionContacts(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Posed);

inline void ApplyAnatomyFlexionContacts(const FAnatomyFlexionContacts& Contacts, const FAnatomyBoneWeights& Binding,
    FVector3f& Position)
{
    for (const auto& Contact : Contacts) Contact.Apply(Binding, Position);
}

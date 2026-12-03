#include "AnatomyFlexionContact.h"

FAnatomyFlexionContacts BuildAnatomyFlexionContacts(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Posed)
{
    FAnatomyFlexionContacts Contacts;
    for (const TCHAR* Joint : {TEXT("calf_l"), TEXT("calf_r"), TEXT("forearm_l"), TEXT("forearm_r")})
    {
        const int32 Bend = Rig.Find(Joint);
        const int32 End = AnatomyLimbPoleEndpoint(Rig, Bend);
        if (End == INDEX_NONE) continue;
        const int32 Parent = Rig.Bones[Bend].Parent;
        if (Parent == INDEX_NONE) continue;
        const auto& Pivot = Posed[Bend].Head;
        const FVector3f ProximalAxis = (Posed[Parent].Head - Pivot).GetSafeNormal();
        const FVector3f DistalAxis = (Posed[End].Head - Pivot).GetSafeNormal();
        const float Dot = FVector3f::DotProduct(ProximalAxis, DistalAxis);
        const float Strength = FMath::SmoothStep(.02f, .55f, Dot);
        if (Strength <= 0.f) continue;
        const FVector3f Normal = (ProximalAxis - DistalAxis).GetSafeNormal();
        if (Normal.IsNearlyZero()) continue;
        const bool bElbow = Rig.Bones[Bend].Id.StartsWith(TEXT("forearm"));
        int32 ProximalTwist = INDEX_NONE, DistalTwist = INDEX_NONE;
        if (bElbow)
        {
            const bool bLeft = Rig.Bones[Bend].Id.EndsWith(TEXT("_l"));
            ProximalTwist = Rig.Find(bLeft ? TEXT("upperarm_twist_l") : TEXT("upperarm_twist_r"));
            DistalTwist = Rig.Find(bLeft ? TEXT("forearm_twist_l") : TEXT("forearm_twist_r"));
        }
        FAnatomyFlexionContact Contact{Parent, ProximalTwist, Bend, DistalTwist, Pivot, Normal, Strength, .029f};
        if (!bElbow)
        {
            Contact.MaxCompression = .060f;
            Contact.ContactClearance = 0.f;
            Contact.BlendWeight = .39f;
            Contact.PressureRamp = .015f;
        }
        Contacts.Add(Contact);
    }
    return Contacts;
}

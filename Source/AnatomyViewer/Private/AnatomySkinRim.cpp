#include "AnatomyRuntime.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/LocalLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/Light.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
struct FRankedRimLight
{
    FAnatomySkinRimLight Parameters;
    float Score;
};

const FName PositionParameters[]{TEXT("SkinRimLightPosition0"), TEXT("SkinRimLightPosition1"), TEXT("SkinRimLightPosition2")};
const FName ColorParameters[]{TEXT("SkinRimLightColor0"), TEXT("SkinRimLightColor1"), TEXT("SkinRimLightColor2")};
const FName ConeParameters[]{TEXT("SkinRimLightCone0"), TEXT("SkinRimLightCone1"), TEXT("SkinRimLightCone2")};
const FName EdgeTransmissionParameter(TEXT("SkinEdgeTransmission"));
const FName EdgeWidthParameter(TEXT("SkinEdgeTransmissionWidth"));
}

void FAnatomyViewerRuntime::SetSkinEdgeTransmission(bool bOn)
{
    if (bSkinEdgeTransmission == bOn) return;
    bSkinEdgeTransmission = bOn;
    bSkinRimLightsDirty = true;
}

void FAnatomyViewerRuntime::SetSkinEdgeTransmissionStrength(float Strength)
{
    SkinEdgeTransmissionStrength = FMath::Clamp(Strength, 0.f, MaxSkinEdgeStrength);
    bSkinRimLightsDirty = true;
}

void FAnatomyViewerRuntime::SetSkinEdgeWidthRatio(float Ratio)
{
    SkinEdgeWidthRatio = FMath::Clamp(Ratio, MinSkinEdgeWidth, 1.f);
    bSkinRimLightsDirty = true;
}

void FAnatomyViewerRuntime::ApplySkinRimLights(UMaterialInstanceDynamic& Material) const
{
    static_assert(SkinRimLightCount == UE_ARRAY_COUNT(PositionParameters) &&
        SkinRimLightCount == UE_ARRAY_COUNT(ColorParameters) && SkinRimLightCount == UE_ARRAY_COUNT(ConeParameters));
    Material.SetScalarParameterValue(EdgeTransmissionParameter,
        bSkinEdgeTransmission ? SkinEdgeTransmissionStrength * SkinEdgeBaseStrength : 0.f);
    Material.SetScalarParameterValue(EdgeWidthParameter, SkinEdgeWidthRatio * SkinEdgeBaseWidth);
    for (int32 Index = 0; Index < SkinRimLightCount; ++Index)
    {
        const auto& Light = SkinRimLights[Index];
        Material.SetVectorParameterValue(PositionParameters[Index], Light.Position);
        Material.SetVectorParameterValue(ColorParameters[Index], Light.Color);
        Material.SetVectorParameterValue(ConeParameters[Index], Light.Cone);
    }
}

void FAnatomyViewerRuntime::UpdateSkinRimLights()
{
    if (!BodyRoot || !bSkinRimLightsDirty) return;
    bSkinRimLightsDirty = false;

    const FVector BodyCenter = BodyRoot->GetComponentTransform().TransformPosition(FVector(0., 0., 90.));
    TArray<FRankedRimLight, TInlineAllocator<8>> Candidates;
    const auto AddLight = [&](const ULightComponent* Light)
    {
        if (!IsValid(Light) || !Light->IsVisible() || Light->Intensity <= 0.f) return;

        const FLinearColor Chroma = Light->GetLightColor();
        FAnatomySkinRimLight Parameters;
        float Energy = Light->Intensity / 450.f;
        float DistanceFalloff = 1.f;
        if (const auto* Local = Cast<ULocalLightComponent>(Light))
        {
            if (Local->AttenuationRadius <= 0.f) return;
            const FVector Position = Local->GetComponentLocation();
            Parameters.Position = FLinearColor(float(Position.X), float(Position.Y), float(Position.Z), 1.f / Local->AttenuationRadius);
            DistanceFalloff += float(FVector::DistSquared(Position, BodyCenter) / FMath::Square(155.));
            if (const auto* Spot = Cast<USpotLightComponent>(Local))
            {
                const FVector Direction = Spot->GetForwardVector();
                const float OuterCosine = FMath::Cos(FMath::DegreesToRadians(Spot->OuterConeAngle));
                Parameters.Cone = FLinearColor(float(Direction.X), float(Direction.Y), float(Direction.Z), OuterCosine);
                Energy /= FMath::Max(.55f, 2.f * (1.f - OuterCosine));
            }
        }
        else if (Cast<UDirectionalLightComponent>(Light))
        {
            const FVector TowardLight = -Light->GetForwardVector();
            Parameters.Position = FLinearColor(float(TowardLight.X), float(TowardLight.Y), float(TowardLight.Z), 0.f);
        }
        else return;
        Parameters.Color = Chroma * FMath::Min(Energy, 5.f);
        const float Score = Parameters.Color.GetLuminance() / DistanceFalloff;
        if (Score > .0001f) Candidates.Add({Parameters, Score});
    };
    for (const auto& Light : RoomLights) AddLight(Light.Component);
    const auto AddCustomLight = [&](const FAnatomyCustomLight& Light)
    {
        if (const auto* Actor = Cast<ALight>(Light.Actor); IsValid(Actor)) AddLight(Actor->GetLightComponent());
    };
    if (const auto* Lights = CustomLightsByScene.Find(SceneIndex))
        for (const auto& Light : *Lights) AddCustomLight(Light);
    if (LightBeingPlaced.IsSet()) AddCustomLight(*LightBeingPlaced);

    Candidates.StableSort([](const FRankedRimLight& A, const FRankedRimLight& B) { return A.Score > B.Score; });
    for (int32 Index = 0; Index < SkinRimLightCount; ++Index)
        SkinRimLights[Index] = Candidates.IsValidIndex(Index) ? Candidates[Index].Parameters : FAnatomySkinRimLight{};

    for (int32 Index = 0; Index < BodyParts.Num(); ++Index)
    {
        if (Data.Parts[Index].Kind != TEXT("skin")) continue;
        const auto& Draw = BodyParts[Index];
        for (auto* Material : Draw.Surfaces) ApplySkinRimLights(*Material);
        for (auto* Material : Draw.SplitPreviewMaterials) ApplySkinRimLights(*Material);
    }
}

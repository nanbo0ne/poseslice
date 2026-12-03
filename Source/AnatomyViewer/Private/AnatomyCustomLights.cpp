#include "AnatomyRuntime.h"

#include "AnatomyViewerMode.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/PointLight.h"
#include "Engine/SpotLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "InputCoreTypes.h"
#include "InputKeyEventArgs.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Slate/SceneViewport.h"

namespace
{
void DestroyLight(AActor*& Actor)
{
    if (IsValid(Actor)) Actor->Destroy();
    Actor = nullptr;
}

bool IsEmitting(const FAnatomyCustomLight& Light)
{
    return Light.bEnabled && Light.Intensity > 0.f &&
        (Light.Color.R > 0.f || Light.Color.G > 0.f || Light.Color.B > 0.f);
}
}

int32 FAnatomyViewerRuntime::GetCustomLightCount() const
{
    const auto* Lights = CustomLightsByScene.Find(SceneIndex);
    return Lights ? Lights->Num() : 0;
}

const FAnatomyCustomLight* FAnatomyViewerRuntime::GetCustomLight() const
{
    const auto* Lights = CustomLightsByScene.Find(SceneIndex);
    return Lights && Lights->IsValidIndex(SelectedCustomLight) ? &(*Lights)[SelectedCustomLight] : nullptr;
}

FAnatomyCustomLight* FAnatomyViewerRuntime::EditCustomLight()
{
    auto* Lights = CustomLightsByScene.Find(SceneIndex);
    return Lights && Lights->IsValidIndex(SelectedCustomLight) ? &(*Lights)[SelectedCustomLight] : nullptr;
}

void FAnatomyViewerRuntime::SelectCustomLight(int32 Index)
{
    SelectedCustomLight = Index >= 0 && Index < GetCustomLightCount() ? Index : INDEX_NONE;
}

void FAnatomyViewerRuntime::SetCustomLightIntensity(float Lumens)
{
    if (auto* Light = EditCustomLight())
    {
        Light->Intensity = FMath::Clamp(Lumens, 0.f, 10000.f);
        UpdateCustomLight(*Light);
        UpdateInspectionMaterials();
    }
}

void FAnatomyViewerRuntime::SetCustomLightHeight(float Cm)
{
    if (auto* Light = EditCustomLight())
    {
        Light->Height = FMath::Clamp(Cm, 5.f, 800.f);
        UpdateCustomLight(*Light);
    }
}

void FAnatomyViewerRuntime::SetCustomLightColor(FLinearColor Color)
{
    if (auto* Light = EditCustomLight())
    {
        Light->Color = Color.GetClamped();
        UpdateCustomLight(*Light);
        UpdateInspectionMaterials();
    }
}

void FAnatomyViewerRuntime::SetCustomLightSpot(bool bSpot)
{
    if (auto* Light = EditCustomLight())
    {
        if (Light->bSpot == bSpot) return;
        Light->bSpot = bSpot;
        DestroyLight(Light->Actor);
        UpdateCustomLight(*Light);
    }
}

void FAnatomyViewerRuntime::SetCustomLightAngles(float YawDegrees, float PitchDegrees)
{
    if (auto* Light = EditCustomLight())
    {
        Light->Yaw = FMath::Clamp(YawDegrees, -180.f, 180.f);
        Light->Pitch = FMath::Clamp(PitchDegrees, -90.f, 90.f);
        UpdateCustomLight(*Light);
    }
}

void FAnatomyViewerRuntime::SetCustomLightCone(float Degrees)
{
    if (auto* Light = EditCustomLight())
    {
        Light->Cone = FMath::Clamp(Degrees, 4.f, 80.f);
        UpdateCustomLight(*Light);
    }
}

void FAnatomyViewerRuntime::SetCustomLightEnabled(bool bOn)
{
    if (auto* Light = EditCustomLight())
    {
        Light->bEnabled = bOn;
        UpdateCustomLight(*Light);
        UpdateInspectionMaterials();
    }
}

void FAnatomyViewerRuntime::DeleteCustomLight()
{
    auto* Light = EditCustomLight();
    if (!Light) return;
    DestroyLight(Light->Actor);
    auto& Lights = CustomLightsByScene.FindChecked(SceneIndex);
    Lights.RemoveAt(SelectedCustomLight);
    bSkinRimLightsDirty = true;
    SelectCustomLight(FMath::Min(SelectedCustomLight, Lights.Num() - 1));
    UpdateInspectionMaterials();
}

void FAnatomyViewerRuntime::UpdateCustomLight(FAnatomyCustomLight& Light)
{
    const FVector Position = Light.FloorPosition + FVector::UpVector * Light.Height;
    const FRotator Direction(Light.Pitch, Light.Yaw, 0.);
    if (!IsValid(Light.Actor))
    {
        UWorld* World = Owner.GetWorld();
        if (!World) return;
        if (Light.bSpot) Light.Actor = World->SpawnActor<ASpotLight>(Position, Direction);
        else Light.Actor = World->SpawnActor<APointLight>(Position, Direction);
        if (!IsValid(Light.Actor)) return;
        auto* Lamp = CastChecked<UPointLightComponent>(CastChecked<ALight>(Light.Actor)->GetLightComponent());
        Lamp->SetMobility(EComponentMobility::Movable);
        // Use virtual shadow maps for user-positioned lamps near skin to avoid noisy ray-traced highlights.
        Lamp->SetCastRaytracedShadows(ECastRayTracedShadow::Disabled);
        Lamp->SetIntensityUnits(ELightUnits::Lumens);
        Lamp->SetAttenuationRadius(1000.f);
        Lamp->SetSourceRadius(14.f);
        Lamp->SetSpecularScale(.58f);
    }
    Light.Actor->SetActorLocationAndRotation(Position, Direction);
    auto* Lamp = CastChecked<UPointLightComponent>(CastChecked<ALight>(Light.Actor)->GetLightComponent());
    Lamp->SetIntensity(Light.Intensity);
    Lamp->SetLightColor(Light.Color);
    Lamp->SetVisibility(IsEmitting(Light));
    if (auto* Spot = Cast<USpotLightComponent>(Lamp))
    {
        Spot->SetOuterConeAngle(Light.Cone);
        Spot->SetInnerConeAngle(Light.Cone * .65f);
    }
    bSkinRimLightsDirty = true;
}

void FAnatomyViewerRuntime::ReleaseCustomLightActors()
{
    if (auto* Lights = CustomLightsByScene.Find(SceneIndex))
    {
        for (auto& Light : *Lights) DestroyLight(Light.Actor);
    }
}

void FAnatomyViewerRuntime::RestoreCustomLightActors()
{
    if (auto* Lights = CustomLightsByScene.Find(SceneIndex))
    {
        for (auto& Light : *Lights) UpdateCustomLight(Light);
    }
    SelectCustomLight(GetCustomLightCount() - 1);
    UpdateInspectionMaterials();
}

bool FAnatomyViewerRuntime::UsesUnlitMaterials() const
{
    if (!bInspectionView || (LightBeingPlaced.IsSet() && IsEmitting(*LightBeingPlaced))) return false;
    const auto* Lights = CustomLightsByScene.Find(SceneIndex);
    return !Lights || !Lights->ContainsByPredicate(IsEmitting);
}

void FAnatomyViewerRuntime::UpdateInspectionMaterials()
{
    const bool bUnlit = UsesUnlitMaterials();
    if (PreviousInspectionMaterialState.IsSet() && *PreviousInspectionMaterialState == bUnlit) return;
    PreviousInspectionMaterialState = bUnlit;
    const float Inspection = bUnlit ? 1.f : 0.f;
    for (auto* Material : GapMaterials) Material->SetScalarParameterValue(TEXT("InspectionUnlit"), Inspection);
    for (const auto& Draw : BodyParts)
    {
        Draw.CapMaterial->SetScalarParameterValue(TEXT("InspectionUnlit"), Inspection);
        for (auto* Material : Draw.Surfaces) Material->SetScalarParameterValue(TEXT("InspectionUnlit"), Inspection);
        for (auto* Material : Draw.SplitPreviewMaterials) Material->SetScalarParameterValue(TEXT("InspectionUnlit"), Inspection);
    }
}

void FAnatomyViewerRuntime::ToggleLightPlacement()
{
    if (bPlacingLight) { CancelLightPlacement(); return; }
    if (!Camera || !Data.Scenes.IsValidIndex(SceneIndex)) return;
    bPlacingLight = true;
    UpdateViewportDragCursorPolicy();
}

void FAnatomyViewerRuntime::CancelLightPlacement()
{
    if (!bPlacingLight) return;
    if (LightBeingPlaced.IsSet())
    {
        DestroyLight(LightBeingPlaced->Actor);
        LightBeingPlaced.Reset();
        bSkinRimLightsDirty = true;
        UpdateInspectionMaterials();
    }
    DestroyLight(LightPlacementMarker);
    bPlacingLight = false;
    UpdateViewportDragCursorPolicy();
}

void FAnatomyViewerRuntime::UpdateLightPlacementMarker()
{
    if (!LightBeingPlaced.IsSet()) return;
    const FVector Position = LightBeingPlaced->FloorPosition + FVector::UpVector * LightBeingPlaced->Height;
    if (!IsValid(LightPlacementMarker))
    {
        UStaticMesh* Sphere = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Sphere.Sphere"));
        if (!Sphere) return;
        auto* Marker = Owner.GetWorld()->SpawnActor<AStaticMeshActor>(Position, FRotator::ZeroRotator);
        if (!Marker) return;
        LightPlacementMarker = Marker;
        auto* Mesh = Marker->GetStaticMeshComponent();
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetStaticMesh(Sphere);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetCastShadow(false);
        Mesh->SetRelativeScale3D(FVector(.10));
        if (auto* Material = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_SectionCap.M_SectionCap")))
        {
            auto* Tint = UMaterialInstanceDynamic::Create(Material, Marker);
            Tint->SetVectorParameterValue(TEXT("Tint"), FLinearColor(.13f, .68f, 1.f));
            Tint->SetScalarParameterValue(TEXT("InspectionUnlit"), 1.f);
            Mesh->SetMaterial(0, Tint);
        }
    }
    LightPlacementMarker->SetActorLocation(Position);
}

bool FAnatomyViewerRuntime::HandleLightPlacementInput(const FInputKeyEventArgs& Params)
{
    if (!bPlacingLight) return false;
    if (Params.Key == EKeys::Escape && Params.Event == IE_Pressed)
    {
        CancelLightPlacement();
        return true;
    }
    if (Params.Key != EKeys::LeftMouseButton || Params.bIsTouchEvent || !Params.Viewport) return false;

    // Slate has already cached this button event's viewport coordinates. Read them
    // before other events can advance the cursor, even if the full drag fits in one frame.
    const FIntPoint Cursor(Params.Viewport->GetMouseX(), Params.Viewport->GetMouseY());
    if (Params.Event == IE_Pressed && !LightBeingPlaced.IsSet())
    {
        const FIntPoint Size = Params.Viewport->GetSizeXY();
        if (Cursor.X >= 0 && Cursor.X < Size.X && Cursor.Y >= 0 && Cursor.Y < Size.Y)
        {
            BeginLightDrag(Cursor);
        }
    }
    if (Params.Event == IE_Released && LightBeingPlaced.IsSet())
    {
        UpdateLightDragHeight(Cursor.Y);
        auto& Lights = CustomLightsByScene.FindOrAdd(SceneIndex);
        SelectedCustomLight = Lights.Add(MoveTemp(*LightBeingPlaced));
        LightBeingPlaced.Reset();
        CancelLightPlacement();
    }
    return true;
}

void FAnatomyViewerRuntime::BeginLightDrag(FIntPoint Cursor)
{
    FVector Start, Ray;
    if (!Owner.DeprojectScreenPositionToWorld(float(Cursor.X), float(Cursor.Y), Start, Ray) || Ray.Z >= -.001 || Start.Z <= 0.) return;
    // Scene assets share a world-Z zero floor; the unlit scene uses the same placement reference.
    const double Distance = -Start.Z / Ray.Z;
    if (Distance > 1600.) return;
    const FVector Floor = Start + Ray * Distance;
    PlacementStartY = Cursor.Y;
    PlacementCmPerPixel = FMath::Clamp(Range * .00235, .25, 1.8);
    FVector2D Ground, Raised;
    if (Owner.ProjectWorldLocationToScreen(Floor, Ground) &&
        Owner.ProjectWorldLocationToScreen(Floor + FVector::UpVector * 100., Raised) && Ground.Y - Raised.Y > 20.)
    {
        PlacementCmPerPixel = FMath::Clamp(100. / (Ground.Y - Raised.Y), .20, 2.5);
    }
    auto& Draft = LightBeingPlaced.Emplace();
    Draft.FloorPosition = Floor;
    Draft.Height = 5.f;
    UpdateCustomLight(Draft);
    UpdateLightPlacementMarker();
    UpdateInspectionMaterials();
}

void FAnatomyViewerRuntime::UpdateLightDragHeight(int32 CursorY)
{
    auto& Draft = *LightBeingPlaced;
    const double UpwardPixels = double(PlacementStartY) - CursorY;
    const float Height = float(FMath::Clamp(5. + UpwardPixels * PlacementCmPerPixel, 5., 800.));
    if (Height == Draft.Height) return;
    Draft.Height = Height;
    UpdateCustomLight(Draft);
    UpdateLightPlacementMarker();
}

void FAnatomyViewerRuntime::TickLightPlacement(const FSceneViewport* Viewport)
{
    if (!LightBeingPlaced.IsSet()) return;
    if (!Viewport || !Viewport->HasMouseCapture())
    {
        // The window lost its drag capture without a button-up event.
        CancelLightPlacement();
        return;
    }
    if (Viewport->GetMouseX() != -1 || Viewport->GetMouseY() != -1)
    {
        UpdateLightDragHeight(Viewport->GetMouseY());
    }
}

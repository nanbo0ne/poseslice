#include "AnatomyRuntime.h"
#include "AnatomyLanguage.h"

#include "AnatomyRender.h"
#include "AnatomyViewerMode.h"
#include "Async/Async.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/SpotLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DynamicRHI.h"
#include "Engine/DirectionalLight.h"
#include "Engine/Engine.h"
#include "Engine/RectLight.h"
#include "Engine/GameViewportClient.h"
#include "Engine/SpotLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/GameUserSettings.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/Parse.h"
#include "ProceduralMeshComponent.h"
#include "RHI.h"
#include "RHIStats.h"
#include "Slate/SceneViewport.h"
#include "Widgets/SWidget.h"
#include "Widgets/SWindow.h"

namespace
{
const TCHAR* SettingsSection = TEXT("AnatomyViewer.Quality");

bool FitStartupWindow(UGameViewportClient& Viewport)
{
    if (!IsRunningGame()) return true;
    if (!FSlateApplication::IsInitialized()) return false;
    const TCHAR* CommandLine = FCommandLine::Get();
    FString ResolutionOverride;
    int32 DimensionOverride = 0;
    if (FParse::Param(CommandLine, TEXT("Windowed")) || FParse::Param(CommandLine, TEXT("Fullscreen")) ||
        FParse::Param(CommandLine, TEXT("SimMobile")) || FParse::Param(CommandLine, TEXT("RenderOffscreen")) ||
        FParse::Value(CommandLine, TEXT("Res="), ResolutionOverride) ||
        FParse::Value(CommandLine, TEXT("ResX="), DimensionOverride) ||
        FParse::Value(CommandLine, TEXT("ResY="), DimensionOverride))
        return true;

    FSceneViewport* SceneViewport = Viewport.GetGameViewport();
    const TSharedPtr<SWindow> Window = Viewport.GetWindow();
    UGameUserSettings* Settings = GEngine->GetGameUserSettings();
    if (!SceneViewport || !Window || !Window->GetNativeWindow() || !Settings) return false;
    const FSlateRect ClientRect = Window->GetClientRectInScreen();
    const FSlateRect WorkArea = FSlateApplication::Get().GetWorkArea(ClientRect);
    const double DpiScale = FMath::Max(1., double(Window->GetDPIScaleFactor()));
    const double MaxWidth = WorkArea.Right - WorkArea.Left - 40. * DpiScale;
    const double MaxHeight = WorkArea.Bottom - WorkArea.Top - 80. * DpiScale;
    if (MaxWidth <= 0. || MaxHeight <= 0.) return false;

    const bool bWindowed = Window->GetWindowMode() == EWindowMode::Windowed;
    const FVector2D ClientSize = ClientRect.GetSize();
    const FVector2D Desired = bWindowed && ClientSize.X > 0. && ClientSize.Y > 0. ? ClientSize : FVector2D(1280., 720.);
    const double Scale = FMath::Min3(1., MaxWidth / Desired.X, MaxHeight / Desired.Y);
    const double Sides = 10. * DpiScale;
    const bool bFits = ClientRect.Left >= WorkArea.Left + Sides && ClientRect.Right <= WorkArea.Right - Sides &&
        ClientRect.Top >= WorkArea.Top + 32. * DpiScale && ClientRect.Bottom <= WorkArea.Bottom - Sides;
    if (bWindowed && Scale >= 1. && bFits) return true;

    const FIntPoint Resolution(FMath::Max(1, FMath::FloorToInt(Desired.X * Scale)),
        FMath::Max(1, FMath::FloorToInt(Desired.Y * Scale)));
    Settings->SetFullscreenMode(EWindowMode::Windowed);
    Settings->SetScreenResolution(Resolution);
    Settings->ApplyResolutionSettings(false);
    // Resize the live window and swapchain even if the saved resolution already matched.
    SceneViewport->ResizeFrame(Resolution.X, Resolution.Y, EWindowMode::Windowed);
    Window->MoveWindowTo(FVector2D((WorkArea.Left + WorkArea.Right - Resolution.X) * .5,
        (WorkArea.Top + WorkArea.Bottom - Resolution.Y) * .5));
    Settings->ConfirmVideoMode();
    return Window->GetWindowMode() == EWindowMode::Windowed;
}

USceneComponent* AddRoot(AActor& Actor)
{
    auto* Root = NewObject<USceneComponent>(&Actor);
    Actor.SetRootComponent(Root);
    Actor.AddInstanceComponent(Root);
    Root->RegisterComponent();
    return Root;
}

void ConsoleSetting(const TCHAR* Name, float Value)
{
    if (IConsoleVariable* Setting = IConsoleManager::Get().FindConsoleVariable(Name))
    {
        Setting->Set(Value, ECVF_SetByGameOverride);
    }
}

FLinearColor CutColor(const FString& Layer)
{
    if (Layer == TEXT("muscle")) return FLinearColor(.43, .105, .096);
    if (Layer == TEXT("skin")) return FLinearColor(.53, .32, .25);
    if (Layer == TEXT("bone")) return FLinearColor(.57, .45, .30);
    if (Layer == TEXT("breast_fat")) return FLinearColor(.64, .45, .24);
    if (Layer == TEXT("breast_gland")) return FLinearColor(.66, .39, .34);
    if (Layer == TEXT("arteries")) return FLinearColor(.50, .084, .066);
    if (Layer == TEXT("veins")) return FLinearColor(.15, .22, .36);
    if (Layer == TEXT("nerves") || Layer == TEXT("brain")) return FLinearColor(.62, .44, .30);
    if (Layer == TEXT("lymph")) return FLinearColor(.36, .44, .22);
    return FLinearColor(.43, .18, .145);
}

void SetTexture(UMaterialInstanceDynamic& Material, const TCHAR* Parameter, const FString& Path)
{
    if (Path.IsEmpty()) return;
    if (UTexture* Texture = LoadObject<UTexture>(nullptr, *Path)) Material.SetTextureParameterValue(Parameter, Texture);
}

void FitSkinToLighting(UMaterialInstanceDynamic& Material, const FString& SceneId)
{
    // The diffuse profile and surface highlight are independent of the cinematic edge.
    const bool bGalleryA = SceneId == TEXT("gallery");
    const bool bGalleryB = SceneId == TEXT("gallery_overhead");
    const bool bHospital = SceneId == TEXT("hospital");
    const bool bSunset = SceneId == TEXT("apartment_sunset");
    const bool bStudio = SceneId == TEXT("studio");
    const float Diffusion = bGalleryA || bStudio ? .93f : bHospital ? .83f : bSunset ? .85f : .88f;
    const float Specular = bGalleryA ? .68f : bGalleryB ? .77f : bSunset ? .84f : .91f;
    Material.SetScalarParameterValue(TEXT("SkinDiffuseScatter"), Diffusion);
    Material.SetScalarParameterValue(TEXT("SkinSpecularScale"), Specular);
}
}

FAnatomyViewerRuntime::FAnatomyViewerRuntime(AAnatomyViewerController& InOwner) : Owner(InOwner) {}

void FAnatomyViewerRuntime::Start()
{
    InitAnatomyLanguage();
    GConfig->GetBool(TEXT("AnatomyViewer.Display"), TEXT("ApproxFill"), bShowApproxFill, GGameUserSettingsIni);
    Owner.bShowMouseCursor = true;
    FInputModeGameAndUI Input;
    Input.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
    Owner.SetInputMode(Input);
    if (GEngine && GEngine->GameViewport)
    {
        GEngine->GameViewport->SetMouseCaptureMode(EMouseCaptureMode::CaptureDuringMouseDown);
    }
    UpdateViewportDragCursorPolicy();
    if (Data.Load(Status) && CreateBody())
    {
        Camera = Owner.GetWorld()->SpawnActor<ACameraActor>();
        auto* Lens = Camera->GetCameraComponent();
        Lens->SetConstraintAspectRatio(false);
        Lens->bOverrideAspectRatioAxisConstraint = true;
        Owner.SetViewTarget(Camera);
        const bool bChestPilot = FParse::Param(FCommandLine::Get(), TEXT("AnatomyChestPilot"));
        const TCHAR* StartupSceneId = bChestPilot ? TEXT("apartment") : TEXT("gallery");
        const int32 StartupScene = Data.Scenes.IndexOfByPredicate([StartupSceneId](const FAnatomyScene& Scene) {
            return Scene.Id == StartupSceneId;
        });
        SwitchScene(FMath::Max(0, StartupScene));
        FTextureMemoryStats Memory;
        RHIGetTextureMemoryStats(Memory);
        bRayTracingAvailable = GRHISupportsRayTracing && GRHISupportsInlineRayTracing &&
            Memory.DedicatedVideoMemory >= 7ll * 1024 * 1024 * 1024;
        int32 Saved = INDEX_NONE;
        if (bChestPilot)
        {
            SetQuality(bRayTracingAvailable ? 2 : 1, false, false);
            ChangePlane({.08, .12, 1.}, 1.400513);
            LookAt = BodyRoot->GetComponentTransform().TransformPosition(FVector(0., 0., 139.));
            Range = 145.;
            UpdateCamera();
        }
        else if (GConfig && GConfig->GetInt(SettingsSection, TEXT("Preset"), Saved, GGameUserSettingsIni) &&
            Saved >= 0 && Saved <= 2 && (Saved != 2 || bRayTracingAvailable)) SetQuality(Saved, false, false);
        else DetectQuality();
    }
    if (GEngine && GEngine->GameViewport)
    {
        Panel = BuildPanel();
        GEngine->GameViewport->AddViewportWidgetContent(Panel.ToSharedRef(), 10);
    }
}

void FAnatomyViewerRuntime::UpdateViewportDragCursorPolicy()
{
    if (GEngine && GEngine->GameViewport)
        GEngine->GameViewport->SetHideCursorDuringCapture(!Pose.bMode && !bCutGuideVisible && !bPlacingLight);
}

void FAnatomyViewerRuntime::Stop()
{
    GuideDrag.Reset();
    CutGuideVisuals.Destroy();
    CancelLightPlacement();
    ReleaseCustomLightActors();
    if (Panel && GEngine && GEngine->GameViewport) GEngine->GameViewport->RemoveViewportWidgetContent(Panel.ToSharedRef());
    Panel.Reset();
    for (AActor* Actor : RoomActors) if (IsValid(Actor)) Actor->Destroy();
    if (IsValid(Camera)) Camera->Destroy();
    Puppet = FAnatomyPuppet{};
    bPuppetMode = false;
    if (IsValid(Body)) Body->Destroy();
}

UMaterialInstanceDynamic* FAnatomyViewerRuntime::CreateMaterial(const FString& Id, UObject* Outer, bool bRoom, bool bSkin)
{
    const FAnatomyMaterial Spec = Data.Materials.FindRef(Id);
    const TCHAR* Path = bRoom ? TEXT("/Game/Anatomy/Materials/M_Environment.M_Environment") :
        bSkin ? TEXT("/Game/Anatomy/Materials/M_Skin.M_Skin") :
        Spec.Sss > 0.01f ? TEXT("/Game/Anatomy/Materials/M_SoftTissue.M_SoftTissue") : TEXT("/Game/Anatomy/Materials/M_Anatomy.M_Anatomy");
    UMaterialInterface* Template = LoadObject<UMaterialInterface>(nullptr, Path);
    if (!Template) Template = UMaterial::GetDefaultMaterial(MD_Surface);
    auto* Instance = UMaterialInstanceDynamic::Create(Template, Outer);
    const bool bStudioBackdrop = bRoom && Data.Scenes.IsValidIndex(SceneIndex) && Data.Scenes[SceneIndex].Id == TEXT("studio");
    Instance->SetScalarParameterValue(TEXT("InspectionUnlit"), UsesUnlitMaterials() ? 1.f : bStudioBackdrop ? .27f : 0.f);
    FLinearColor Tint = bSkin ? FLinearColor(Spec.Color.R * .90f, Spec.Color.G * .91f, Spec.Color.B * .94f, Spec.Color.A) : Spec.Color;
    if (bStudioBackdrop) Tint *= .54f;
    Instance->SetVectorParameterValue(TEXT("Tint"), Tint);
    Instance->SetScalarParameterValue(TEXT("Opacity"), Spec.Color.A);
    Instance->SetScalarParameterValue(TEXT("Roughness"), Spec.Roughness);
    Instance->SetScalarParameterValue(TEXT("Metallic"), Spec.Metallic);
    if (bSkin)
    {
        FitSkinToLighting(*Instance, Data.Scenes.IsValidIndex(SceneIndex) ? Data.Scenes[SceneIndex].Id : FString());
        ApplySkinRimLights(*Instance);
    }
    else Instance->SetScalarParameterValue(TEXT("Scattering"), Spec.Sss);
    Instance->SetScalarParameterValue(TEXT("UseRoughnessMap"), Spec.RoughnessAsset.IsEmpty() ? 0.f : 1.f);
    Instance->SetScalarParameterValue(TEXT("UseSpecularMap"), Spec.SpecularAsset.IsEmpty() ? 0.f : 1.f);
    SetTexture(*Instance, TEXT("Albedo"), Spec.ColorAsset);
    SetTexture(*Instance, TEXT("NormalMap"), Spec.NormalAsset);
    SetTexture(*Instance, TEXT("RoughnessMap"), Spec.RoughnessAsset);
    SetTexture(*Instance, TEXT("OpacityMap"), Spec.OpacityAsset);
    SetTexture(*Instance, TEXT("SpecularMap"), Spec.SpecularAsset);
    return Instance;
}

bool FAnatomyViewerRuntime::CreateBody()
{
    CutData = MakeShared<TArray<FCutPartData>, ESPMode::ThreadSafe>();
    CutData->Reserve(Data.Parts.Num());
    for (const auto& Part : Data.Parts)
    {
        anatomy_cut::Mesh Mesh;
        if (!Data.ReadMesh(Part.File, Mesh, Status)) return false;
        FCutPartData Prepared;
        Prepared.Kind = Part.Kind;
        Prepared.Layer = Part.Layer;
        Prepared.bMuscle = Part.Layer == TEXT("muscle");
        for (const auto& Vertex : Mesh.vertices)
        {
            const auto& Point = Vertex.position;
            Prepared.Bounds += FVector(Point.x, Point.y, Point.z);
        }
        Prepared.Exterior = anatomy_cut::PrepareMesh(MoveTemp(Mesh));
        if (!Part.VolumeFile.IsEmpty())
        {
            anatomy_cut::Mesh Volume;
            if (!Data.ReadMesh(Part.VolumeFile, Volume, Status)) return false;
            Prepared.Volume = MakeUnique<anatomy_cut::PreparedMesh>(anatomy_cut::PrepareMesh(MoveTemp(Volume)));
        }
        CutData->Add(MoveTemp(Prepared));
    }

    for (const auto& Layer : Data.Layers) LayerVisibility.Add(Layer.Id, Layer.bVisible);
    Body = Owner.GetWorld()->SpawnActor<AActor>();
    BodyRoot = AddRoot(*Body);
    auto* CapTemplate = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_SectionCap.M_SectionCap"));
    if (!CapTemplate) CapTemplate = UMaterial::GetDefaultMaterial(MD_Surface);
    auto* LungCapTemplate = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_LungSection.M_LungSection"));
    auto* MarrowCapTemplate = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_MarrowSection.M_MarrowSection"));
    BodyParts.Reserve(Data.Parts.Num());
    for (int32 Index = 0; Index < Data.Parts.Num(); ++Index)
    {
        const FAnatomyPart& Part = Data.Parts[Index];
        auto& Draw = BodyParts.AddDefaulted_GetRef();
        Draw.bApproxMarrow = Part.Kind == TEXT("marrow");
        Draw.bApproxFill = Part.Kind == TEXT("fill") || Draw.bApproxMarrow;
        Draw.Cap = AddAnatomyMesh(*BodyRoot);
        const bool bLung = Part.Id == TEXT("Female_Respiratory_Lungs") && LungCapTemplate;
        auto* SectionTemplate = Draw.bApproxMarrow && MarrowCapTemplate ? MarrowCapTemplate : (bLung ? LungCapTemplate : CapTemplate);
        Draw.CapMaterial = UMaterialInstanceDynamic::Create(SectionTemplate, Body);
        Draw.Cap->SetMaterial(0, Draw.CapMaterial);
        if (Draw.bApproxFill)
        {
            if (!Draw.bApproxMarrow) ApproxFillLayers.Add(Part.Layer);
            Draw.Cap->SetCastShadow(false);
            const FAnatomyMaterial* Spec = Part.Materials.IsEmpty() ? nullptr : Data.Materials.Find(Part.Materials[0]);
            Draw.CapMaterial->SetVectorParameterValue(TEXT("Tint"), Spec ? Spec->Color : FLinearColor(.56, .45, .27));
            const float Scale = Draw.bApproxMarrow ? 22.f : 13.f;
            Draw.CapMaterial->SetVectorParameterValue(TEXT("ReliefScale"), FLinearColor(Scale, Scale, 0., 0.));
            continue;
        }
        LayerVisibility.FindOrAdd(Part.Layer, true);
        Draw.Exterior = AddAnatomyMesh(*BodyRoot);
        Draw.Clipped = AddAnatomyMesh(*BodyRoot);
        for (const FString& Material : Part.Materials) Draw.Surfaces.Add(CreateMaterial(Material, Body, false, Part.Kind == TEXT("skin")));
        UploadAnatomyMesh(*Draw.Exterior, (*CutData)[Index].Exterior.mesh, Draw.Surfaces, &Draw.ExteriorTopology);
        const bool bMuscle = Part.Layer == TEXT("muscle");
        const bool bBone = Part.Layer == TEXT("bone");
        Draw.CapMaterial->SetVectorParameterValue(TEXT("Tint"), bLung ? FLinearColor(.52, .235, .21) : CutColor(Part.Layer));
        const float Scale = bBone ? 40.f : 15.f;
        const FLinearColor ReliefScale = bMuscle ? FLinearColor(8., 47., 0., 0.) : FLinearColor(Scale, Scale, 0., 0.);
        Draw.CapMaterial->SetVectorParameterValue(TEXT("ReliefScale"), ReliefScale);
        Draw.CapMaterial->SetScalarParameterValue(TEXT("ReliefStrength"), bLung ? .72f : bBone ? .35f : bMuscle ? .34f : .50f);
    }
    InitializePose();
    Status.Reset();
    return true;
}

void FAnatomyViewerRuntime::SwitchScene(int32 Index)
{
    if (!BodyRoot || !Data.Scenes.IsValidIndex(Index)) return;
    GuideDrag.Reset();
    CancelLightPlacement();
    ReleaseCustomLightActors();
    for (AActor* Actor : RoomActors) if (IsValid(Actor)) Actor->Destroy();
    RoomActors.Reset();
    RoomLights.Reset();
    bSkinRimLightsDirty = true;
    SceneIndex = Index;
    const auto& Scene = Data.Scenes[Index];
    const bool bSunset = Scene.Id == TEXT("apartment_sunset");
    const bool bApartment = Scene.Id == TEXT("apartment") || bSunset;
    const FVector ApartmentSun = bSunset ? FRotator(13., 42., 0.).Vector() : FRotator(43., -58., 0.).Vector();
    const bool bOverheadGallery = Scene.Id == TEXT("gallery_overhead");
    const bool bGallery = Scene.Id == TEXT("gallery") || bOverheadGallery;
    bInspectionView = Scene.Id == TEXT("unlit");
    for (int32 PartIndex = 0; PartIndex < BodyParts.Num(); ++PartIndex)
    {
        if (Data.Parts[PartIndex].Kind != TEXT("skin")) continue;
        const auto& Draw = BodyParts[PartIndex];
        for (auto* Material : Draw.Surfaces) FitSkinToLighting(*Material, Scene.Id);
        for (auto* Material : Draw.SplitPreviewMaterials) FitSkinToLighting(*Material, Scene.Id);
    }
    RestoreCustomLightActors();
    const FQuat Rotation = Scene.bSupine ? FQuat(FVector::ForwardVector, UE_HALF_PI) : FQuat::Identity;
    BodyRoot->SetWorldLocationAndRotation(Scene.BodyOrigin, Rotation);
    UpdatePoseScene(Scene);

    AActor* Room = Owner.GetWorld()->SpawnActor<AActor>();
    RoomActors.Add(Room);
    USceneComponent* Root = AddRoot(*Room);
    if (bApartment)
    {
        auto* SkyMaterial = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_ApartmentSky.M_ApartmentSky"));
        auto* SkySphere = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Sphere.Sphere"));
        if (SkyMaterial && SkySphere)
        {
            auto* Backdrop = NewObject<UStaticMeshComponent>(Room);
            auto* Sky = UMaterialInstanceDynamic::Create(SkyMaterial, Backdrop);
            Sky->SetScalarParameterValue(TEXT("Sunset"), bSunset ? 1.f : 0.f);
            Sky->SetVectorParameterValue(TEXT("SunDirection"),
                FLinearColor(ApartmentSun.X, ApartmentSun.Y, ApartmentSun.Z));
            Backdrop->SetupAttachment(Root);
            Backdrop->SetStaticMesh(SkySphere);
            Backdrop->SetMaterial(0, Sky);
            Backdrop->SetRelativeScale3D(FVector(240.));
            Backdrop->SetCastShadow(false);
            Backdrop->SetAffectDistanceFieldLighting(false);
            Backdrop->SetVisibleInRayTracing(false);
            Backdrop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Room->AddInstanceComponent(Backdrop);
            Backdrop->RegisterComponent();
        }
    }
    if (bInspectionView)
    {
        auto* Backdrop = NewObject<UStaticMeshComponent>(Room);
        Backdrop->SetupAttachment(Root);
        Backdrop->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Sphere.Sphere")));
        Backdrop->SetMaterial(0, LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Anatomy/Materials/M_InspectionBackdrop.M_InspectionBackdrop")));
        Backdrop->SetRelativeScale3D(FVector(80.));
        Backdrop->SetCastShadow(false);
        Backdrop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Room->AddInstanceComponent(Backdrop);
        Backdrop->RegisterComponent();
        ResetCamera();
        ChangePlane(Plane.normal, Plane.offset, bEnabled);
        return;
    }
    bool bWasStatic = false;
    // Use the measured open-roof geometry directly in both gallery presets.
    if (!bGallery && !Scene.StaticAsset.IsEmpty())
    {
        if (auto* Static = LoadObject<UStaticMesh>(nullptr, *Scene.StaticAsset))
        {
            Root->SetMobility(EComponentMobility::Static);
            auto* Runtime = NewObject<UStaticMeshComponent>(Room);
            Runtime->SetupAttachment(Root);
            Runtime->SetStaticMesh(Static);
            // The single gallery mesh includes the opaque stage fixture and room enclosure.
            if (bGallery) Runtime->SetCastShadow(false);
            Runtime->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Runtime->SetMobility(EComponentMobility::Static);
            Room->AddInstanceComponent(Runtime);
            Runtime->RegisterComponent();
            bool bFoundEverySlot = Runtime->GetNumMaterials() > 0;
            for (int32 Slot = 0; Slot < Static->GetStaticMaterials().Num(); ++Slot)
            {
                const FString Key = Static->GetStaticMaterials()[Slot].MaterialSlotName.ToString();
                if (Data.Materials.Contains(Key)) Runtime->SetMaterial(Slot, CreateMaterial(Key, Room, true));
                else
                {
                    bFoundEverySlot = false;
                    UE_LOG(LogTemp, Warning, TEXT("Anatomy room %s has an unmapped material slot %s"), *Scene.Id, *Key);
                }
            }
            bWasStatic = bFoundEverySlot;
            if (!bWasStatic) Runtime->DestroyComponent();
        }
    }
    if (!bWasStatic)
    {
        for (const auto& Part : Scene.Parts)
        {
            anatomy_cut::Mesh Mesh;
            if (!Data.ReadMesh(Part.File, Mesh, Status)) continue;
            TArray<UMaterialInstanceDynamic*> Materials;
            for (const FString& Material : Part.Materials) Materials.Add(CreateMaterial(Material, Room, true));
            auto* Runtime = AddAnatomyMesh(*Root);
            if (bGallery) Runtime->SetCastShadow(false);
            UploadAnatomyMesh(*Runtime, Mesh, Materials);
        }
    }

    const auto Spot = [this, bGallery](FVector Position, FVector Target, float Power, float Cone, float Radius, FColor Tint,
        bool bKey, float EnableAt = .2f)
    {
        ASpotLight* Light = Owner.GetWorld()->SpawnActor<ASpotLight>(Position, (Target - Position).Rotation());
        RoomActors.Add(Light);
        auto* Lamp = CastChecked<USpotLightComponent>(Light->GetLightComponent());
        Lamp->SetMobility(EComponentMobility::Movable);
        Lamp->SetIntensityUnits(ELightUnits::Lumens);
        Lamp->SetOuterConeAngle(Cone);
        Lamp->SetInnerConeAngle(Cone * .62f);
        Lamp->SetIntensity(Power);
        Lamp->SetSourceRadius(Radius);
        Lamp->SetAttenuationRadius(1350.f);
        Lamp->SetLightColor(FLinearColor(Tint));
        Lamp->SetCastRaytracedShadows(bKey && !bGallery ? ECastRayTracedShadow::UseProjectSetting : ECastRayTracedShadow::Disabled);
        if (bGallery && !bKey) Lamp->SetCastShadows(false);
        Lamp->ContactShadowLength = bKey && !bGallery ? 10.f : 0.f;
        Lamp->ContactShadowLengthInWS = true;
        Lamp->ContactShadowCastingIntensity = .75f;
        Lamp->MarkRenderStateDirty();
        RoomLights.Add({Lamp, Power, bKey ? -1.f : EnableAt});
        return Lamp;
    };

    if (bGallery)
    {
        const FVector Stage = Scene.BodyOrigin;
        const auto GallerySpot = [this](FVector Source, FVector Aim, float Lumens, float Cone, float Radius, int32 Samples)
        {
            const FRotator Direction = (Aim - Source).Rotation();
            FAnatomyCustomLight Fixture;
            Fixture.FloorPosition = FVector(Source.X, Source.Y, 0.);
            Fixture.Height = static_cast<float>(Source.Z);
            Fixture.Intensity = Lumens;
            Fixture.Yaw = static_cast<float>(Direction.Yaw);
            Fixture.Pitch = static_cast<float>(Direction.Pitch);
            Fixture.Cone = Cone;
            Fixture.Color = FLinearColor(FColor(255, 248, 238));
            Fixture.bSpot = true;
            UpdateCustomLight(Fixture);
            if (auto* Actor = Cast<ASpotLight>(Fixture.Actor))
            {
                auto* Lamp = CastChecked<USpotLightComponent>(Actor->GetLightComponent());
                Lamp->SetCastRaytracedShadows(ECastRayTracedShadow::UseProjectSetting);
                Lamp->SetSourceRadius(Radius);
                Lamp->SetAttenuationRadius(540.f);
                Lamp->SetSpecularScale(.32f);
                Lamp->SetSamplesPerPixel(Samples);
                RoomActors.Add(Actor);
                RoomLights.Add({Lamp, Lumens, -1.f});
            }
        };
        if (bOverheadGallery)
        {
            const FVector Aim = Stage + FVector(0., 0., 64.);
            for (int32 LightIndex = 0; LightIndex < 6; ++LightIndex)
            {
                const double Angle = FMath::DegreesToRadians(15. + 60. * LightIndex);
                const FVector Offset(115. * FMath::Cos(Angle), 115. * FMath::Sin(Angle), 278.);
                GallerySpot(Stage + Offset, Aim, 36.f, 35.f, 30.f, 3);
            }
        }
        else
        {
            // 13% of the reference used during the interactive lighting review.
            GallerySpot(Stage + FVector(-103., 143., 224.), Stage + FVector(0., 0., 91.), 18.85f, 44.f, 27.f, 3);
        }
    }
    else if (Scene.Id == TEXT("hospital"))
    {
        Spot(FVector(125., 30., 220.), Scene.CameraTarget, 1340, 50, 16, FColor(250, 252, 255), true);
        Spot(FVector(-150., 140., 284.), Scene.CameraTarget, 700, 59, 32, FColor(238, 246, 255), false);
        Spot(FVector(160., -120., 280.), Scene.CameraTarget, 440, 62, 31, FColor::White, false, .38f);
    }
    else if (Scene.Id == TEXT("studio"))
    {
        const FVector Center = Scene.BodyOrigin + FVector(0., 0., 92.);
        for (int32 LightIndex = 0; LightIndex < 6; ++LightIndex)
        {
            const double Angle = FMath::DegreesToRadians(20. + 60. * LightIndex);
            const FVector Position = Center + FVector(267. * FMath::Cos(Angle), 267. * FMath::Sin(Angle), 78.);
            auto* Fixture = Owner.GetWorld()->SpawnActor<ARectLight>(Position, (Center - Position).Rotation());
            RoomActors.Add(Fixture);
            auto* Lamp = CastChecked<URectLightComponent>(Fixture->GetLightComponent());
            Lamp->SetMobility(EComponentMobility::Movable);
            Lamp->SetIntensityUnits(ELightUnits::Lumens);
            Lamp->SetSourceWidth(235.f);
            Lamp->SetSourceHeight(185.f);
            Lamp->SetBarnDoorAngle(88.f);
            Lamp->SetBarnDoorLength(0.f);
            Lamp->SetAttenuationRadius(780.f);
            Lamp->SetLightColor(FLinearColor::White);
            Lamp->SetSpecularScale(.08f);
            Lamp->SetCastShadows(false);
            RoomLights.Add({Lamp, 90.f, -1.f});
        }
        // A weak overhead light anchors the feet without banding from screen-space shadows.
        auto* Lamp = Spot(Center + FVector(0., 0., 235.), Center, 150, 58, 46, FColor::White, true);
        Lamp->SetSpecularScale(0.f);
        Lamp->SetAttenuationRadius(510.f);
        Lamp->SetCastRaytracedShadows(ECastRayTracedShadow::Disabled);
        Lamp->ContactShadowLength = 0.f;
        Lamp->MarkRenderStateDirty();
    }
    else if (bApartment)
    {
        if (bSunset)
        {
            // Low afternoon rays enter from the open front; the far wall blocks this elevation.
            auto* Sun = Owner.GetWorld()->SpawnActor<ADirectionalLight>(Scene.BodyOrigin, (-ApartmentSun).Rotation());
            RoomActors.Add(Sun);
            auto* Lamp = CastChecked<UDirectionalLightComponent>(Sun->GetLightComponent());
            Lamp->SetMobility(EComponentMobility::Movable);
            Lamp->SetLightColor(FLinearColor(FColor(255, 169, 107)));
            Lamp->SetLightSourceAngle(1.6f);
            Lamp->SetIndirectLightingIntensity(.55f);
            Lamp->SetSpecularScale(.66f);
            Lamp->SetCastRaytracedShadows(ECastRayTracedShadow::UseProjectSetting);
            RoomLights.Add({Lamp, 350.f, -1.f});
            Spot(FVector(-168., 120., 217.), FVector(-5., 0., 103.), 435, 67, 46, FColor(214, 231, 255), false, .08f);
        }
        else
        {
            Spot(FVector(115., -142., 238.), FVector(5., -2., 48.), 1450, 62, 32, FColor(233, 244, 255), false);
            Spot(FVector(-128., 104., 244.), FVector(0., 0., 92.), 1830, 55, 29, FColor(251, 251, 248), true);
            Spot(FVector(131., 112., 187.), FVector(0., 0., 79.), 365, 59, 38, FColor(240, 247, 255), false, .34f);
        }

        const FVector BounceTarget = Scene.BodyOrigin + FVector(0., 0., 103.);
        const auto Bounce = [this, &Scene, BounceTarget, bSunset](FVector Offset, float Lumens)
        {
            const FVector Position = Scene.BodyOrigin + Offset;
            auto* Fixture = Owner.GetWorld()->SpawnActor<ARectLight>(Position, (BounceTarget - Position).Rotation());
            RoomActors.Add(Fixture);
            auto* Lamp = CastChecked<URectLightComponent>(Fixture->GetLightComponent());
            Lamp->SetMobility(EComponentMobility::Movable);
            Lamp->SetIntensityUnits(ELightUnits::Lumens);
            Lamp->SetSourceWidth(225.f);
            Lamp->SetSourceHeight(185.f);
            Lamp->SetBarnDoorLength(0.f);
            Lamp->SetAttenuationRadius(430.f);
            Lamp->SetLightColor(FLinearColor(bSunset ? FColor(205, 224, 255) : FColor(243, 248, 255)));
            Lamp->SetSpecularScale(.06f);
            Lamp->SetIndirectLightingIntensity(.25f);
            Lamp->SetCastShadows(false);
            RoomLights.Add({Lamp, Lumens, -1.f});
        };
        if (bSunset)
        {
            Bounce(FVector(14., -58., 269.), 155.f);
            Bounce(FVector(-158., 102., 174.), 75.f);
        }
        else
        {
            Bounce(FVector(10., -28., 312.), 255.f);
            Bounce(FVector(170., -98., 146.), 110.f);
            Bounce(FVector(-157., -54., 162.), 105.f);
            Bounce(FVector(8., 189., 150.), 100.f);
        }
    }
    SetLighting(.6f);
    ResetCamera();
    ChangePlane(Plane.normal, Plane.offset, bEnabled);
}

float FAnatomyViewerRuntime::LightingMultiplier() const
{
    return .30f + Lighting * (7.f / 6.f);
}

void FAnatomyViewerRuntime::SetLighting(float Value)
{
    Lighting = FMath::Clamp(Value, 0.f, 1.f);
    const bool bSunset = Data.Scenes.IsValidIndex(SceneIndex) && Data.Scenes[SceneIndex].Id == TEXT("apartment_sunset");
    const float SceneIntensity = LightingMultiplier() * (bSunset ? .30f : 1.f);
    // Fade in optional fills at their original intensity thresholds.
    const float FillLevel = bSunset ? FMath::Max(0.f, (SceneIntensity - .30f) * (6.f / 7.f)) : Lighting;
    for (const FAnatomyLight& Light : RoomLights)
    {
        const float Blend = Light.EnableAt < 0.f ? 1.f :
            FMath::SmoothStep(Light.EnableAt, FMath::Max(.6f, Light.EnableAt + .22f), FillLevel);
        Light.Component->SetIntensity(Light.Lumens * SceneIntensity * Blend);
    }
    bSkinRimLightsDirty = true;
}

void FAnatomyViewerRuntime::ResetCamera()
{
    if (!Camera || !Data.Scenes.IsValidIndex(SceneIndex)) return;
    const auto& Scene = Data.Scenes[SceneIndex];
    LookAt = Scene.CameraTarget;
    const FVector Delta = LookAt - Scene.CameraPosition;
    const FRotator Rotation = Delta.Rotation();
    Yaw = Rotation.Yaw;
    Pitch = Rotation.Pitch;
    Range = Delta.Size() * (Scene.Id == TEXT("apartment") || Scene.Id == TEXT("apartment_sunset") ? 1.13 : 1.);
    auto* Lens = Camera->GetCameraComponent();
    Lens->SetFieldOfView(Scene.CameraFov);
    Lens->PostProcessBlendWeight = 1.f;
    Lens->PostProcessSettings.bOverride_AutoExposureMethod = true;
    Lens->PostProcessSettings.AutoExposureMethod = AEM_Manual;
    Lens->PostProcessSettings.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
    Lens->PostProcessSettings.AutoExposureApplyPhysicalCameraExposure = false;
    Lens->PostProcessSettings.bOverride_AutoExposureBias = true;
    Lens->PostProcessSettings.AutoExposureBias = Scene.Id == TEXT("gallery") ? -.56f :
        Scene.Id == TEXT("gallery_overhead") ? .02f : Scene.Id == TEXT("hospital") ? -2.5f :
        Scene.Id == TEXT("studio") ? -1.40f : Scene.Id == TEXT("apartment_sunset") ? -2.60f : bInspectionView ? 0.f : -2.38f;
    Lens->PostProcessSettings.bOverride_DynamicGlobalIlluminationMethod = bInspectionView;
    Lens->PostProcessSettings.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::None;
    Lens->PostProcessSettings.bOverride_ReflectionMethod = bInspectionView;
    Lens->PostProcessSettings.ReflectionMethod = EReflectionMethod::None;
    Lens->PostProcessSettings.bOverride_BloomIntensity = true;
    Lens->PostProcessSettings.BloomIntensity = bInspectionView ? 0.f : .16f;
    UpdateCamera();
}

void FAnatomyViewerRuntime::UpdateCamera() const
{
    const FRotator Rotation(Pitch, Yaw, 0.);
    Camera->SetActorLocationAndRotation(LookAt - Rotation.Vector() * Range, Rotation);
}

void FAnatomyViewerRuntime::Tick(float Delta)
{
    // The engine can still own the game window with its startup movie player during BeginPlay.
    if (!bStartupWindowFitted && GEngine && GEngine->GameViewport)
        bStartupWindowFitted = FitStartupWindow(*GEngine->GameViewport);
    if (!Camera)
    {
        TickPoseQa();
        return;
    }
    const FSceneViewport* Viewport = GEngine && GEngine->GameViewport ? GEngine->GameViewport->GetGameViewport() : nullptr;
    if (Viewport)
    {
        const FIntPoint Size = Viewport->GetSizeXY();
        if (Size.X > 0 && Size.Y > 0)
        {
            // Extend the original framing into the spare space, including during a live resize.
            auto* Lens = Camera->GetCameraComponent();
            Lens->SetAspectRatioAxisConstraint(Size.X <= Size.Y * Lens->AspectRatio
                ? AspectRatio_MaintainXFOV : AspectRatio_MaintainYFOV);
        }
    }
    const bool bHandlePlacement = bPlacingLight;
    if (bHandlePlacement) TickLightPlacement(Viewport);
    TickPose(Delta, Viewport);
    UpdateSkinRimLights();
    const bool bMiddle = Owner.IsInputKeyDown(EKeys::MiddleMouseButton);
    bool bUpdateCamera = false;
    if (Viewport && Viewport->HasMouseCapture() && !LightBeingPlaced.IsSet() && !GuideDrag.IsSet() && !Pose.Drag.IsSet() &&
        (bMiddle || (!bHandlePlacement && Owner.IsInputKeyDown(EKeys::LeftMouseButton))))
    {
        // MouseX/Y axis values have already been scaled and smoothed by PlayerInput.
        // Use raw, frame-accumulated motion so the camera sensitivity is per pixel.
        const double X = Owner.GetInputVectorKeyState(EKeys::MouseX).X;
        const double Y = Owner.GetInputVectorKeyState(EKeys::MouseY).X;
        if (X != 0. || Y != 0.)
        {
            const bool bPan = bMiddle &&
                (Owner.IsInputKeyDown(EKeys::LeftShift) || Owner.IsInputKeyDown(EKeys::RightShift));
            if (bPan)
            {
                const FRotator Current(Pitch, Yaw, 0.);
                LookAt += Current.RotateVector(FVector(0., -X, -Y)) * Range * .00235;
            }
            else
            {
                Yaw = FMath::UnwindDegrees(Yaw + X * .36);
                Pitch = FMath::Clamp(Pitch + Y * .36, -88., 87.);
            }
            bUpdateCamera = true;
        }
    }
    const double Wheel = Owner.GetInputVectorKeyState(EKeys::MouseWheelAxis).X;
    if (Wheel != 0. && !GuideDrag.IsSet() && !Pose.Drag.IsSet())
    {
        Range = FMath::Clamp(Range * FMath::Pow(.86, Wheel), 23., 420.);
        bUpdateCamera = true;
    }
    if (!GuideDrag.IsSet() && Owner.WasInputKeyJustPressed(EKeys::F)) ResetCamera();
    if (bUpdateCamera) UpdateCamera();
    TickCutGuide(Viewport);

    const double Time = FPlatformTime::Seconds();
    if (HasActiveDiscs() && !bCutRunning && !IsPoseChanging() && Time - LastRequest >= .04)
    {
        const bool bSettled = Time - LastEdit >= .20;
        if (bSettled ? LastSettled != Revision : LastPreview != Revision) StartCut(bSettled);
    }
    if (bAutoQuality) MeasureQuality(Delta);
    TickPoseQa();
    TickPosePointerQa();
    TickPoseViewQa();
    TickDiscQa();
    if (bRefreshPanel && Panel && GEngine && GEngine->GameViewport)
    {
        bRefreshPanel = false;
        GEngine->GameViewport->RemoveViewportWidgetContent(Panel.ToSharedRef());
        Panel = BuildPanel();
        GEngine->GameViewport->AddViewportWidgetContent(Panel.ToSharedRef(), 10);
    }
}

void FAnatomyViewerRuntime::SetQuality(int32 Index, bool bSave, bool bApplyResolution)
{
    if (Index == 2 && !bRayTracingAvailable) Index = 1;
    Quality = FMath::Clamp(Index, 0, 2);
    const float Scale = Quality == 2 ? 86.f : Quality == 1 ? 76.f : 100.f;
    if (bApplyResolution && GEngine)
    {
        if (UGameUserSettings* Settings = GEngine->GetGameUserSettings())
        {
            const FIntPoint Screen = Settings->GetDesktopResolution();
            const int32 IdealHeight = Quality == 0 ? 720 : Quality == 1 ? 1080 : 1440;
            const int32 Height = FMath::Clamp(Screen.Y - 72, 540, IdealHeight);
            const int32 Width = FMath::Max(960, FMath::Min(Screen.X - 48, Height * 16 / 9));
            Settings->SetFullscreenMode(EWindowMode::Windowed);
            Settings->SetScreenResolution(FIntPoint(Width, Height));
            Settings->ApplyResolutionSettings(false);
            if (bSave) Settings->SaveSettings();
        }
    }
    ConsoleSetting(TEXT("r.AntiAliasingMethod"), 4.f);
    ConsoleSetting(TEXT("r.ScreenPercentage"), Scale);
    ConsoleSetting(TEXT("sg.ShadowQuality"), Quality + 1.f);
    ConsoleSetting(TEXT("sg.GlobalIlluminationQuality"), Quality + 1.f);
    ConsoleSetting(TEXT("sg.ReflectionQuality"), Quality + 1.f);
    ConsoleSetting(TEXT("r.DynamicGlobalIlluminationMethod"), Quality == 0 ? 0.f : 1.f);
    ConsoleSetting(TEXT("r.ReflectionMethod"), Quality == 0 ? 2.f : 1.f);
    ConsoleSetting(TEXT("r.Lumen.HardwareRayTracing"), Quality == 2 ? 1.f : 0.f);
    ConsoleSetting(TEXT("r.RayTracing.Shadows"), Quality == 2 ? 1.f : 0.f);
    if (bSave && GConfig)
    {
        if (bAutoQuality && bMeasurementPlane && Revision == MeasurementRevision)
        {
            ChangePlane(PreviousPlane.normal, PreviousPlane.offset, bPreviousSection);
        }
        bAutoQuality = false;
        bMeasurementPlane = false;
        GConfig->SetInt(SettingsSection, TEXT("Preset"), Quality, GGameUserSettingsIni);
        GConfig->Flush(false, GGameUserSettingsIni);
    }
}

void FAnatomyViewerRuntime::DetectQuality()
{
    if (!Camera || bAutoQuality) return;
    SetQuality(bRayTracingAvailable ? 2 : 1, false, false);
    bAutoQuality = true;
    bMeasurementPlane = true;
    PreviousPlane = Plane;
    bPreviousSection = bEnabled;
    ChangePlane({.08, .12, 1.}, 1.400513);
    MeasurementRevision = Revision;
    MeasureStart = FPlatformTime::Seconds();
    MeasureTime = 0.;
    MeasureFrames = 0;
    LastMeasureStep = -1;
}

void FAnatomyViewerRuntime::MeasureQuality(float Delta)
{
    const double Elapsed = FPlatformTime::Seconds() - MeasureStart;
    if (Elapsed < 1.5) return;
    const int32 Step = FMath::FloorToInt((Elapsed - 1.5) * 5.);
    if (bMeasurementPlane && Revision == MeasurementRevision && Step != LastMeasureStep)
    {
        ChangePlane({.08, .12, 1.}, 1.401 + FMath::Sin(Step * .40) * .055);
        MeasurementRevision = Revision;
        LastMeasureStep = Step;
    }
    MeasureTime += Delta;
    ++MeasureFrames;
    if (MeasureTime < 1.6) return;
    const double Fps = MeasureFrames / MeasureTime;
    if (Fps < 30. && Quality > 0)
    {
        SetQuality(Quality - 1, false, false);
        MeasureStart = FPlatformTime::Seconds();
        MeasureTime = 0.;
        MeasureFrames = 0;
        LastMeasureStep = -1;
        return;
    }
    SetQuality(Quality, true, false);
}

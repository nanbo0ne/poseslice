#pragma once

#include "AnatomyData.h"
#include "AnatomyCutGuideVisuals.h"
#include "AnatomyPoseState.h"
#include "AnatomyRender.h"
#include "AnatomyPuppet.h"

class AAnatomyViewerController;
class AActor;
class ACameraActor;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;
class USceneComponent;
class ULightComponent;
class SWidget;
class FSceneViewport;
struct FInputKeyEventArgs;
struct FAnatomyPoseQaState;

enum class EAnatomySectionMode : uint8 { Off, Cut, Split };

struct FCutAttachment
    {
        int32 Bone = INDEX_NONE;
        FVector Point = FVector::ZeroVector;
        FVector Normal = FVector::UpVector;
    };

struct FAnatomyDisc
{
    anatomy_cut::Plane Plane{{0., 0., 1.}, .9};
    FVector Pivot{0., 0., .9}, Angles = FVector::ZeroVector;
    EAnatomySectionMode Mode = EAnatomySectionMode::Off;
    bool bUnlimited = true;
    double RadiusCm = 10., GapCm = 18.;
    int32 Choice = INDEX_NONE;
    TOptional<FCutAttachment> Attachment;
};
struct FDiscFeedback
{
    TArray<TArray<FVector>> Outlines;
    TArray<int32> Candidates;
    bool bPartial = false;
};
struct FSectionWork
{
    struct FPiece
    {
        int32 Part;
        anatomy_cut::SectionResult Mesh;
        anatomy_cut::SectionResult Positive;
    };
    int64 Revision = 0;
    int64 PoseRevision = -1;
    TSharedPtr<TArray<FCutPartData>, ESPMode::ThreadSafe> PoseRepository;
    TArray<FDiscFeedback> Feedback;
    bool bFinite = false;
    double CutMs = 0.;
    bool bPhysical = false;
    bool bSplit = false;
    TArray<FPiece> Pieces;
    anatomy_cut::Mesh Gap;
    anatomy_cut::Mesh PositiveGap;
};

struct FCutPartData
{
    anatomy_cut::PreparedMesh Exterior;
    TUniquePtr<anatomy_cut::PreparedMesh> Volume;
    FBox3d Bounds = FBox3d(ForceInit);
    FString Kind;
    FString Layer;
    bool bMuscle = false;
};

struct FBodyPartComponent
{
    UProceduralMeshComponent* Exterior = nullptr;
    UProceduralMeshComponent* Clipped = nullptr;
    UProceduralMeshComponent* Cap = nullptr;
    UProceduralMeshComponent* SplitPreview = nullptr;
    UProceduralMeshComponent* SplitPhysical = nullptr;
    UProceduralMeshComponent* SplitCap = nullptr;
    TArray<UMaterialInstanceDynamic*> Surfaces;
    TArray<UMaterialInstanceDynamic*> SplitPreviewMaterials;
    FAnatomyRenderTopology ExteriorTopology, SplitPreviewTopology;
    int64 ExteriorPoseRevision = -1, SplitPreviewPoseRevision = -1;
    UMaterialInstanceDynamic* CapMaterial = nullptr;
    bool bApproxFill = false;
    bool bApproxMarrow = false;
    bool bMoveExterior = false;
    bool bSplitCapsReady = false;
};

struct FAnatomyLight
{
    ULightComponent* Component;
    float Lumens;
    float EnableAt;
};

struct FAnatomySkinRimLight
{
    FLinearColor Position = FLinearColor::Black;
    FLinearColor Color = FLinearColor::Black;
    FLinearColor Cone = FLinearColor(0.f, 0.f, 0.f, -1.f);
};

struct FAnatomyCustomLight
{
    FVector FloorPosition = FVector::ZeroVector;
    FLinearColor Color = FLinearColor::White;
    float Intensity = 600.f;
    float Height = 180.f;
    float Yaw = 0.f;
    float Pitch = -65.f;
    float Cone = 38.f;
    bool bSpot = false;
    bool bEnabled = true;
    AActor* Actor = nullptr;
};

struct FAnatomyGuideDrag
{
    int32 Axis = INDEX_NONE;
    int32 Ring = INDEX_NONE;
    FVector CutAnchor, InitialNormal, InitialCutAngles;
    FVector WorldAnchor, WorldAxis;
    FVector2D StartCursor, ScreenCenter, ScreenAxis;
    FQuat BodyRotation;
    TArray<FVector2D> RingPoints;
    double RingPixelRadius = 1.;
    double StartAlong = 0.;
    double CentimetersPerPixel = 1.;
    double RingStartAngle = 0.;
    double RingAngle = 0.;
    bool bRayAxis = false;
};

struct FAnatomyViewerRuntime
{
    explicit FAnatomyViewerRuntime(AAnatomyViewerController& Owner);
    void Start();
    void Stop();
    void Tick(float Delta);
    void CompleteCut(FSectionWork&& Work);

    AAnatomyViewerController& Owner;
    FAnatomyData Data;
    FAnatomyPoseState Pose;
    FString Status;
    TSharedPtr<SWidget> Panel;
    TSharedPtr<TArray<FCutPartData>, ESPMode::ThreadSafe> CutData;
    TArray<FBodyPartComponent> BodyParts;
    FAnatomyPuppet Puppet;
    bool bPuppetMode = false;
    TArray<AActor*> RoomActors;
    TArray<FAnatomyLight> RoomLights;
    static constexpr int32 SkinRimLightCount = 3;
    FAnatomySkinRimLight SkinRimLights[SkinRimLightCount];
    bool bSkinRimLightsDirty = true;
    bool bSkinEdgeTransmission = false;
    static constexpr float SkinEdgeBaseStrength = .41f;
    static constexpr float MaxSkinEdgeStrength = 2.f;
    static constexpr float SkinEdgeBaseWidth = 1.90f;
    static constexpr float MinSkinEdgeWidth = .10f / SkinEdgeBaseWidth;
    float SkinEdgeTransmissionStrength = 1.f;
    float SkinEdgeWidthRatio = 1.f;
    float Lighting = .6f;
    bool bInspectionView = false;
    TMap<FString, bool> LayerVisibility;
    TSet<FString> ApproxFillLayers;
    AActor* Body = nullptr;
    ACameraActor* Camera = nullptr;
    USceneComponent* BodyRoot = nullptr;
    UProceduralMeshComponent* GapCap = nullptr;
    UProceduralMeshComponent* SplitGapCap = nullptr;
    TArray<UMaterialInstanceDynamic*> GapMaterials;
    int32 SceneIndex = INDEX_NONE;
    int32 Quality = 1;
    bool bRayTracingAvailable = false;
    bool bAutoQuality = false;
    bool bStartupWindowFitted = false;
    bool bEnabled = false;
    bool bShowApproxFill = true;
    bool bSmoothSection = false;
    bool bGapCapsReady = false;
    bool bCutRunning = false;
    bool bHasCutRange = false;
    EAnatomySectionMode SectionMode = EAnatomySectionMode::Off;
    TArray<FAnatomyDisc> Discs{FAnatomyDisc{}};
    TArray<FDiscFeedback> DiscFeedback;
    int32 SelectedDisc = 0;
    void SaveSelectedDisc();
    void SelectDisc(int32 Index);
    void AddDisc();
    void RemoveDisc();
    void SetDiscRadius(double Cm);
    bool HasActiveDiscs() const;
    bool NeedsFiniteSection() const;
    bool bFiniteDisplayed = false;
    bool bRefreshPanel = false;
    void TickDiscQa();
    static constexpr double MaxSplitGap = 60.;
    double SplitGap = 18.;
    FVector CutAngles = FVector::ZeroVector;
    FVector CutPivot = FVector(0., 0., .9);
    TOptional<FCutAttachment> CutAttachment;
    FVector2D CachedCutRange = FVector2D(-.05, 1.87);
    int64 Revision = 0;
    int64 LastPreview = -1;
    int64 LastSettled = -1;
    double LastEdit = 0.;
    double LastRequest = 0.;
    double Yaw = 0., Pitch = 0., Range = 250.;
    FVector LookAt = FVector::ZeroVector;
    double MeasureStart = 0., MeasureTime = 0.;
    int32 MeasureFrames = 0;
    bool bMeasurementPlane = false;
    bool bPreviousSection = false;
    int64 MeasurementRevision = -1;
    int32 LastMeasureStep = -1;
    anatomy_cut::Plane PreviousPlane;
    anatomy_cut::Plane Plane{{0., 0., 1.}, .9};

    bool CreateBody();
    void SwitchScene(int32 Index);
    void ResetCamera();
    void SetLighting(float Value);
    void SetSkinEdgeTransmission(bool bOn);
    void SetSkinEdgeTransmissionStrength(float Strength);
    void SetSkinEdgeWidthRatio(float Ratio);
    float LightingMultiplier() const;
    bool IsPlacingLight() const { return bPlacingLight; }
    void ToggleLightPlacement();
    bool HandleLightPlacementInput(const FInputKeyEventArgs& Params);
    int32 GetCustomLightCount() const;
    int32 GetSelectedCustomLight() const { return SelectedCustomLight; }
    void SelectCustomLight(int32 Index);
    const FAnatomyCustomLight* GetCustomLight() const;
    void SetCustomLightIntensity(float Lumens);
    void SetCustomLightHeight(float Cm);
    void SetCustomLightColor(FLinearColor Color);
    void SetCustomLightSpot(bool bSpot);
    void SetCustomLightAngles(float Yaw, float Pitch);
    void SetCustomLightCone(float Degrees);
    void SetCustomLightEnabled(bool bOn);
    void DeleteCustomLight();
    void UpdateCamera() const;
    void UpdateClip();
    void StartCut(bool bPhysical);
    void ChangePlane(anatomy_cut::Vec3 Direction, double Offset, bool bOn = true, bool bFromPose = false);
    void SetSectionMode(EAnatomySectionMode Mode);
    void SetSplitGap(float Amount);
    void SetApproxFill(bool bOn);
    void SetSectionSmooth(bool bOn);
    bool IsApproxFillVisible(const FBodyPartComponent& Draw) const;
    void SetAxis(int32 Axis, bool bOn = true);
    void SetAngle(int32 Axis, float Degrees);
    float GetAngle(int32 Axis) const;
    void SetCutOffset(double Offset);
    bool IsCutGuideVisible() const { return bCutGuideVisible; }
    void SetCutGuideVisible(bool bVisible);
    bool HandleCutGuideInput(const FInputKeyEventArgs& Params);
    bool HandlePoseInput(const FInputKeyEventArgs& Params);
    void DrawPoseOverlay(class UCanvas& Canvas);
    int32 GetActiveAxis() const;
    FVector2D SectionRange() const;
    void SetLayer(const FString& Id, bool bOn);
    void SetQuality(int32 Index, bool bSave = true, bool bApplyResolution = true);
    void DetectQuality();
    void MeasureQuality(float Delta);
    TSharedRef<SWidget> BuildPanel();
    TSharedRef<SWidget> BuildPosePanel();
    UMaterialInstanceDynamic* CreateMaterial(const FString& Id, UObject* Outer, bool bRoom, bool bSkin = false);

private:
    FAnatomyCutGuideVisuals CutGuideVisuals;
    TOptional<FAnatomyGuideDrag> GuideDrag;
    bool bCutGuideVisible = false;

    FVector CutGuideAnchor() const;
    double CutGuideScale(FVector WorldAnchor) const;
    FQuat CutGuideFrame(const FQuat& BodyRotation) const;
    int32 PickCutGuideRing(FVector2D Cursor, FVector Center, const FQuat& RingRotation, double Scale,
        FVector2D ScreenCenter, double RingPixelRadius, FAnatomyGuideDrag* Drag = nullptr) const;
    bool BeginCutGuideDrag(FVector2D Cursor);
    void UpdateCutGuideDrag(FVector2D Cursor);
    void TickCutGuide(const FSceneViewport* Viewport);
    TMap<int32, TArray<FAnatomyCustomLight>> CustomLightsByScene;
    TOptional<FAnatomyCustomLight> LightBeingPlaced;
    AActor* LightPlacementMarker = nullptr;
    int32 SelectedCustomLight = INDEX_NONE;
    bool bPlacingLight = false;
    TOptional<bool> PreviousInspectionMaterialState;
    double PlacementCmPerPixel = 1.;
    int32 PlacementStartY = 0;

    FAnatomyCustomLight* EditCustomLight();
    void CancelLightPlacement();
    void BeginLightDrag(FIntPoint Cursor);
    void TickLightPlacement(const FSceneViewport* Viewport);
    void UpdateLightDragHeight(int32 CursorY);
    void UpdateCustomLight(FAnatomyCustomLight& Light);
    void UpdateLightPlacementMarker();
    void ReleaseCustomLightActors();
    void RestoreCustomLightActors();
    bool UsesUnlitMaterials() const;
    void UpdateInspectionMaterials();
    void UpdateSkinRimLights();
    void ApplySkinRimLights(UMaterialInstanceDynamic& Material) const;

    void InitializePose();
    void SetCutFollowPose(bool bFollow);
    void SaveCutAttachment();
    void ApplyCutAttachment();
    FAnatomyPosedBone CutAttachmentBone() const;
    void UpdateViewportDragCursorPolicy();
    void UpdatePoseScene(const FAnatomyScene& Scene);
    void TickPose(float Delta, const FSceneViewport* Viewport);
    void UpdatePoseDrag(FVector2D Cursor);
    bool IsPoseChanging() const;
    const FBox3d& PartBounds(int32 Part) const;
    FVector2D PoseCutRange(FVector Normal) const;
    void RequestPose();
    void SetSoftTissuePressure(bool bOn);
    void SetPuppetMode(bool bOn);
    void UpdatePuppet();
    void SettlePose();
    void PresentPose(FAnatomyPoseFrame&& Frame, FAnatomyPose&& Source, double Time, int64 Generation);
    void UpdatePoseExterior(int32 Part);
    void UpdatePoseSplitPreview(int32 Part);
    void TogglePoseMode();
    void SelectWholeBodyRotation();
    void ResetSelectedJoint();
    void SavePoseUndo();
    void SavePoseUndo(const FAnatomyPose& Before);
    void UndoPose();
    void ResetPose();
    FVector GetJointAngles() const;
    void SetJointAngle(int32 Axis, float Degrees);
    void BeginPoseImport();
    void ImportPoseFile(const FString& File);
    void SelectPoseClip(int32 Index);
    void SamplePoseClip(double Time);
    void SetPosePlaying(bool bPlaying);
    void StepPoseClip(int32 Frames);
    TSharedPtr<FAnatomyPoseQaState> PoseQa;
    void TickPoseQa();
    void TickPosePointerQa();
    void TickPoseViewQa();
    void RecordPoseQaCut(const FSectionWork& Work);
};

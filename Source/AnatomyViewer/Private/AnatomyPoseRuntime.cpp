#include "AnatomyLanguage.h"
#include "Engine/Canvas.h"
#include "AnatomyRuntime.h"

#include "AnatomyCutGuideMath.h"
#include "AnatomyPep.h"
#include "AnatomyPoseGizmo.h"
#include "AnatomyViewerMode.h"
#include "Async/Async.h"
#include "Camera/CameraActor.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GenericPlatform/GenericWindow.h"
#include "ProceduralMeshComponent.h"
#include "Slate/SceneViewport.h"
#include "Widgets/SWindow.h"

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <shobjidl.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

namespace
{
FAnatomyPose NeutralPose(int32 Count)
{
    FAnatomyPose Result;
    Result.Rotations.Init(FQuat4f::Identity, Count);
    return Result;
}

FString OpenAnimationFile()
{
#if PLATFORM_WINDOWS
    const HRESULT Initialized = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    const auto Apartment = [&] { if (SUCCEEDED(Initialized)) CoUninitialize(); };
    IFileOpenDialog* Dialog = nullptr;
    if (FAILED(CoCreateInstance(__uuidof(FileOpenDialog), nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&Dialog))))
    {
        Apartment();
        return {};
    }
    const FString Both=Tr(TEXT("姿势与动画（FBX、PEP）")), Fbx=Tr(TEXT("FBX 动画或姿势")), Pep=Tr(TEXT("Clip Studio 静态姿势"));
    const COMDLG_FILTERSPEC Filters[]{
        {*Both, L"*.fbx;*.pep"},
        {*Fbx, L"*.fbx"},
        {*Pep, L"*.pep"}
    };
    Dialog->SetFileTypes(UE_ARRAY_COUNT(Filters), Filters);
    Dialog->SetOptions(FOS_FORCEFILESYSTEM | FOS_FILEMUSTEXIST | FOS_NOCHANGEDIR);
    Dialog->SetTitle(*Tr(TEXT("导入姿势或动画")));
    HWND Parent = nullptr;
    if (GEngine && GEngine->GameViewport)
    {
        const auto Window = GEngine->GameViewport->GetWindow();
        if (Window && Window->GetNativeWindow())
            Parent = static_cast<HWND>(Window->GetNativeWindow()->GetOSWindowHandle());
    }
    FString File;
    if (SUCCEEDED(Dialog->Show(Parent)))
    {
        IShellItem* Item = nullptr;
        if (SUCCEEDED(Dialog->GetResult(&Item)))
        {
            wchar_t* Path = nullptr;
            if (SUCCEEDED(Item->GetDisplayName(SIGDN_FILESYSPATH, &Path))) File = Path;
            CoTaskMemFree(Path);
            Item->Release();
        }
    }
    Dialog->Release();
    Apartment();
    return File;
#else
    return {};
#endif
}

FQuat4f ToViewerBoneRotation(const FQuat& Value, const FAnatomyRig& Rig)
{
    const int32 Left = Rig.Find(TEXT("thigh_l"));
    const int32 Right = Rig.Find(TEXT("thigh_r"));
    const bool bPositiveXIsRight = Left != INDEX_NONE && Right != INDEX_NONE &&
        Rig.Bones[Right].Head.X > Rig.Bones[Left].Head.X;
    // Viewer +Y is forward, +Z up. A quaternion's vector part transforms as an axial vector.
    return bPositiveXIsRight
        ? FQuat4f(-float(Value.Y), -float(Value.X), -float(Value.Z), float(Value.W))
        : FQuat4f(-float(Value.Y), float(Value.X), float(Value.Z), float(Value.W));
}

bool MouseOnPlane(AAnatomyViewerController& Controller, FVector2D Cursor, FVector Origin, FVector Normal, FVector& Point)
{
    FVector Position, Direction;
    if (!Controller.DeprojectScreenPositionToWorld(Cursor.X, Cursor.Y, Position, Direction)) return false;
    const double Dot = FVector::DotProduct(Direction, Normal);
    if (FMath::Abs(Dot) <= .01) return false;
    Point = Position + Direction * (FVector::DotProduct(Origin - Position, Normal) / Dot);
    return true;
}

bool MovePoseDrag(AAnatomyViewerController& Controller, FVector2D Cursor, const FTransform& BodyTransform,
    const FAnatomyRig& Rig, FAnatomyPoseDrag& Drag, FAnatomyPose& Pose)
{
    const FAnatomyRigBone& Bone = Rig.Bones[Drag.Bone];
    if (!Drag.RestAxis.IsNearlyZero())
    {
        const double Motion = FVector2D::DotProduct(Cursor - Drag.StartCursor, Drag.ScreenTangent);
        double Turn = Motion / Drag.PixelsPerRadian;
        if (!Drag.RotationArc.IsEmpty())
        {
            Drag.CurrentArcAngle = anatomy_guide::TrackRingAngle(Drag.RotationArc.GetData(),
                Drag.RotationArc.Num() - 1, Cursor, Drag.CurrentArcAngle);
            Turn = Drag.CurrentArcAngle - Drag.InitialArcAngle;
        }
        const float Angle = float(Bone.Parent == INDEX_NONE ? FMath::UnwindRadians(Turn) : FMath::Clamp(Turn, -UE_PI, UE_PI));
        const FQuat4f Rotation = ClampAnatomyJoint(Bone,
            Drag.StartPose.Rotations[Drag.Bone] * FQuat4f(Drag.RestAxis, Angle));
        if (Rotation.Equals(Pose.Rotations[Drag.Bone], 1.e-5f)) return false;
        SetAnatomyPoseRotation(Rig, Pose, Drag.Bone, Rotation);
        return true;
    }
    FVector WorldPoint;
    if (!MouseOnPlane(Controller, Cursor, Drag.PlaneOrigin, Drag.PlaneNormal, WorldPoint)) return false;
    const FVector3f Target(BodyTransform.InverseTransformPosition(WorldPoint - Drag.OffsetFromHandle) / 100.);
    if (Bone.Id == TEXT("pelvis"))
    {
        const FVector3f Translation = Drag.StartPose.Translation + Target - Drag.StartGoal;
        if (Translation.Equals(Pose.Translation, .0003f)) return false;
        Pose.Translation = Translation;
        Pose.bNeutral = false;
    }
    else
    {
        if (Target.Equals(Drag.LastGoal, .0003f)) return false;
        Drag.LastGoal = Target;
        if (Drag.FixedEndpoint == INDEX_NONE)
        {
            SetAnatomyLimbTarget(Rig, Pose, Drag.Bone, Target);
        }
        else
        {
            FAnatomyPose Next = Drag.StartPose;
            if (!SetAnatomyLimbPole(Rig, Next, Drag.Bone, Drag.FixedEndpoint, Target)) return false;
            Pose = MoveTemp(Next);
        }
    }
    return true;
}

float AngleOnAxis(FQuat4f Rotation, FVector3f Axis)
{
    if (Rotation.W < 0.f) Rotation *= -1.f;
    const float Projection = FVector3f::DotProduct(FVector3f(Rotation.X, Rotation.Y, Rotation.Z), Axis);
    return FMath::RadiansToDegrees(2.f * FMath::Atan2(Projection, Rotation.W));
}
}

void FAnatomyViewerRuntime::InitializePose()
{
    auto Rig = MakeShared<FAnatomyRig, ESPMode::ThreadSafe>();
    if (!Rig->Load(Data, *CutData, Pose.Message))
    {
        UE_LOG(LogTemp, Warning, TEXT("%s"), *Pose.Message);
        return;
    }
    Pose.Rig = Rig;
    Pose.Desired = NeutralPose(Rig->Bones.Num());
    Pose.DisplayedInput = Pose.Desired;
    Pose.SelectedBone = Rig->Find(TEXT("pelvis"));
    UE_LOG(LogTemp, Display, TEXT("ANATOMY_RIG_READY bones=%d parts=%d"), Rig->Bones.Num(), Rig->Parts.Num());
}

void FAnatomyViewerRuntime::UpdatePoseScene(const FAnatomyScene& Scene)
{
    if (!Pose.Rig) return;
    Pose.Drag.Reset();
    if ((Pose.bMode || !Pose.Desired.bNeutral || Pose.ClipIndex != INDEX_NONE) && !Pose.ContactRooms.Contains(Scene.Id))
    {
        auto Room = MakeShared<FAnatomyContactRoom, ESPMode::ThreadSafe>();
        for (const auto& Part : Scene.Parts)
        {
            anatomy_cut::Mesh Mesh;
            FString Error;
            if (Data.ReadMesh(Part.File, Mesh, Error)) Room->Add(anatomy_cut::PrepareMesh(MoveTemp(Mesh)));
        }
        Pose.ContactRooms.Add(Scene.Id, Room);
    }
    ++Pose.Generation;
    if (!Pose.Desired.bNeutral) RequestPose();
}

bool FAnatomyViewerRuntime::IsPoseChanging() const
{
    return Pose.Requested != Pose.Presented || Pose.bPlaying || Pose.bScrubbing || Pose.Drag.IsSet() ||
        (Pose.Displayed && Pose.Displayed->bPreview);
}

const FBox3d& FAnatomyViewerRuntime::PartBounds(int32 Part) const
{
    return Pose.Displayed ? Pose.Displayed->Parts[Part].Bounds : (*CutData)[Part].Bounds;
}

FVector2D FAnatomyViewerRuntime::PoseCutRange(FVector Normal) const
{
    double Minimum = TNumericLimits<double>::Max(), Maximum = -Minimum;
    for (const auto& Part : Pose.Displayed->Parts)
    {
        const double Center = FVector::DotProduct(Part.Bounds.GetCenter(), Normal);
        const double Radius = FVector::DotProduct(Part.Bounds.GetExtent(), Normal.GetAbs());
        Minimum = FMath::Min(Minimum, Center - Radius);
        Maximum = FMath::Max(Maximum, Center + Radius);
    }
    return {Minimum - .005, Maximum + .005};
}

void FAnatomyViewerRuntime::RequestPose()
{
    ++Pose.Requested;
    if (HasActiveDiscs() && (Pose.Requested == Pose.Presented + 1 || LastSettled == Revision))
        ChangePlane(Plane.normal, Plane.offset, bEnabled, true);
}

void FAnatomyViewerRuntime::SetPuppetMode(bool bOn)
{
    if (bOn == bPuppetMode) return;
    if (bOn)
    {
        if (!BodyRoot || !Pose.Rig || !CutData || !BodyParts.IsValidIndex(Pose.Rig->SkinPart)) return;
        const int32 Index = Pose.Rig->SkinPart;
        if (!Puppet.Build(*BodyRoot, (*CutData)[Index].Exterior.mesh, *Pose.Rig, BodyParts[Index].Surfaces))
        {
            Pose.Message = TEXT("人偶外壳无法生成");
            return;
        }
        for (auto& Disc : Discs) Disc.Mode = EAnatomySectionMode::Off;
        ChangePlane(Plane.normal, Plane.offset, false);
        SetCutGuideVisible(false);
    }
    bPuppetMode = bOn;
    UpdateClip();
}

void FAnatomyViewerRuntime::UpdatePuppet()
{
    if (!bPuppetMode || !Pose.Rig)
    {
        Puppet.Hide();
        return;
    }
    if (Pose.Displayed) Puppet.Present(*Pose.Rig, Pose.Displayed->Bones, true);
    else Puppet.Present(*Pose.Rig, AnatomyForwardKinematics(*Pose.Rig, Pose.Desired), true);
}

void FAnatomyViewerRuntime::SetSoftTissuePressure(bool bOn)
{
    if (Pose.bSoftTissuePressure == bOn) return;
    Pose.bSoftTissuePressure = bOn;
    ++Pose.Generation;
    if (Pose.Rig && !Pose.Desired.bNeutral) RequestPose();
}

void FAnatomyViewerRuntime::SetCutFollowPose(bool bFollow)
{
    if (!bFollow)
    {
        CutAttachment.Reset();
        SaveSelectedDisc();
        return;
    }
    if (!Pose.Rig) return;
    const int32 Bone = Pose.Rig->Bones.IsValidIndex(Pose.SelectedBone) ? Pose.SelectedBone : Pose.Rig->Find(TEXT("pelvis"));
    if (!Pose.Rig->Bones.IsValidIndex(Bone)) return;
    CutAttachment.Emplace();
    CutAttachment->Bone = Bone;
    SaveCutAttachment();
    SaveSelectedDisc();
}

FAnatomyPosedBone FAnatomyViewerRuntime::CutAttachmentBone() const
{
    const int32 Bone = CutAttachment->Bone;
    if (Pose.Displayed) return Pose.Displayed->Bones[Bone];
    return {Pose.Rig->Bones[Bone].Head, FQuat4f::Identity};
}

void FAnatomyViewerRuntime::SaveCutAttachment()
{
    const auto Point = CutGuideAnchor();
    const auto Bone = CutAttachmentBone();
    const FQuat Rotation(Bone.Rotation);
    CutAttachment->Point = Rotation.UnrotateVector(FVector(Point.X, -Point.Y, Point.Z) - FVector(Bone.Head));
    CutAttachment->Normal = Rotation.UnrotateVector(ToUnrealVector(Plane.normal));
}

void FAnatomyViewerRuntime::ApplyCutAttachment()
{
    for (int32 I = 0; I < Discs.Num(); ++I)
    {
        auto& D = Discs[I];
        D.Choice = INDEX_NONE;
        if (I == SelectedDisc || !D.Attachment || !Pose.Displayed) continue;
        const auto& B = Pose.Displayed->Bones[D.Attachment->Bone];
        const FVector P = FVector(B.Head) + FQuat(B.Rotation).RotateVector(D.Attachment->Point);
        const FVector V = FQuat(B.Rotation).RotateVector(D.Attachment->Normal).GetSafeNormal();
        D.Pivot = FVector(P.X, -P.Y, P.Z);
        D.Plane = {{V.X, -V.Y, V.Z}, FVector::DotProduct(P, V)};
    }
    if (CutAttachment)
    {
        const auto Bone = CutAttachmentBone();
        const FQuat Rotation(Bone.Rotation);
        const FVector Point = FVector(Bone.Head) + Rotation.RotateVector(CutAttachment->Point);
        const FVector Direction = Rotation.RotateVector(CutAttachment->Normal).GetSafeNormal();
        CutPivot = FVector(Point.X, -Point.Y, Point.Z);
        const FVector Normal(Direction.X, -Direction.Y, Direction.Z);
        ChangePlane({Normal.X, Normal.Y, Normal.Z}, FVector::DotProduct(CutPivot, Normal), bEnabled, true);
        return;
    }
    ChangePlane(Plane.normal, Plane.offset, bEnabled, true);
}

void FAnatomyViewerRuntime::SettlePose()
{
    LastEdit = FPlatformTime::Seconds() - .20;
    if (Pose.Displayed)
    {
        const double Fps = Pose.FrameIntervalAverage > UE_SMALL_NUMBER ? 1. / Pose.FrameIntervalAverage : 0.;
        UE_LOG(LogTemp, Display, TEXT("ANATOMY_POSE_FRAME revision=%lld evaluate_ms=%.1f preview_fps=%.1f time=%.4f"),
            static_cast<long long>(Pose.Displayed->Revision), Pose.Displayed->EvaluationMs, Fps, Pose.DisplayedTime);
    }
}

void FAnatomyViewerRuntime::TickPose(float Delta, const FSceneViewport* Viewport)
{
    if (!Pose.Rig) return;
    // Allow small frame-timing jitter at a nominal 30 Hz.
    constexpr double PreviewInterval = 1. / 30. - .002;
    if (Pose.Drag)
    {
        // HandlePoseInput consumes the press before PlayerInput records key state.
        if (!Viewport || !Viewport->HasMouseCapture())
        {
            Pose.Drag.Reset();
            SettlePose();
        }
        else UpdatePoseDrag(FVector2D(Viewport->GetMouseX(), Viewport->GetMouseY()));
    }
    if (Pose.bPlaying && Pose.Clips.IsValidIndex(Pose.ClipIndex))
    {
        const double Duration = Pose.Clips[Pose.ClipIndex].DurationSeconds;
        Pose.PlaybackTime = FMath::Min(Pose.PlaybackTime + double(Delta), Duration);
        if (Pose.PlaybackTime >= Duration)
        {
            Pose.bPlaying = false;
            SamplePoseClip(Duration);
        }
        else if (Pose.PlaybackTime - Pose.Time >= PreviewInterval)
        {
            SamplePoseClip(Pose.PlaybackTime);
        }
    }
    const bool bInteractive = Pose.bPlaying || Pose.Drag.IsSet() || Pose.bScrubbing;
    if (!bInteractive && Pose.Displayed && Pose.Displayed->bPreview && Pose.Requested == Pose.Presented)
        RequestPose();
    const double Now = FPlatformTime::Seconds();
    if (Pose.bEvaluating || Pose.Requested == Pose.Presented || Now - Pose.LastEvaluation < PreviewInterval) return;
    Pose.bEvaluating = true;
    Pose.LastEvaluation = Now;
    const TWeakObjectPtr<AAnatomyViewerController> Weak(&Owner);
    const auto Rig = Pose.Rig;
    const auto Geometry = CutData;
    const auto Room = Pose.ContactRooms.FindRef(Data.Scenes[SceneIndex].Id);
    const FTransform BodyTransform = BodyRoot->GetComponentTransform();
    const int64 Version = Pose.Requested, Generation = Pose.Generation;
    const double SampleTime = Pose.Time;
    TBitArray<> PreviewParts;
    if (bInteractive)
    {
        PreviewParts.Init(false, Geometry->Num());
        for (int32 Part = 0; Part < Geometry->Num(); ++Part)
            PreviewParts[Part] = !BodyParts[Part].bApproxFill && LayerVisibility.FindRef(Data.Parts[Part].Layer);
    }
    Async(EAsyncExecution::ThreadPool, [Weak, Rig, Geometry, Room, BodyTransform, Version, Generation,
        SampleTime, Input = Pose.Desired, PreviewParts = MoveTemp(PreviewParts), bInteractive,
        bSoftTissuePressure = Pose.bSoftTissuePressure]() mutable
    {
        auto Frame = EvaluateAnatomyPose(*Rig, *Geometry, Input, BodyTransform, Room.Get(), Version,
            bInteractive ? &PreviewParts : nullptr, true, bSoftTissuePressure);
        AsyncTask(ENamedThreads::GameThread,
            [Weak, Frame = MoveTemp(Frame), Input = MoveTemp(Input), SampleTime, Generation]() mutable
            {
                if (auto* Controller = Weak.Get())
                    if (auto* Runtime = Controller->GetViewer())
                        Runtime->PresentPose(MoveTemp(Frame), MoveTemp(Input), SampleTime, Generation);
            });
    });
}

void FAnatomyViewerRuntime::PresentPose(FAnatomyPoseFrame&& Frame, FAnatomyPose&& Source, double Time, int64 Generation)
{
    Pose.bEvaluating = false;
    const bool bInteractive = Pose.bPlaying || Pose.Drag.IsSet() || Pose.bScrubbing;
    if (Pose.Generation != Generation || (!bInteractive && (Frame.bPreview || Frame.Revision != Pose.Requested))) return;
    const double Now = FPlatformTime::Seconds();
    if (Pose.LastPresented > 0. && bInteractive)
    {
        const double Interval = Now - Pose.LastPresented;
        Pose.FrameIntervalAverage = Pose.FrameIntervalAverage > 0.
            ? FMath::Lerp(Pose.FrameIntervalAverage, Interval, .20) : Interval;
    }
    Pose.LastPresented = Now;
    Pose.Presented = Frame.Revision;
    Pose.DisplayedTime = Time;
    Pose.DisplayedInput = MoveTemp(Source);
    Pose.Displayed = MakeShared<FAnatomyPoseFrame, ESPMode::ThreadSafe>(MoveTemp(Frame));
    Pose.CutRepository.Reset();
    Pose.CutPoseRevision = -1;
    bHasCutRange = false;
    ApplyCutAttachment();
    if (!IsPoseChanging()) SettlePose();
}

void FAnatomyViewerRuntime::UpdatePoseExterior(int32 Part)
{
    if (!Pose.Displayed) return;
    auto& Draw = BodyParts[Part];
    if (Draw.ExteriorPoseRevision != Pose.Displayed->Revision &&
        UpdateAnatomyMeshPose(*Draw.Exterior, Pose.Displayed->Parts[Part].Surface, Draw.ExteriorTopology))
        Draw.ExteriorPoseRevision = Pose.Displayed->Revision;
}

void FAnatomyViewerRuntime::UpdatePoseSplitPreview(int32 Part)
{
    if (!Pose.Displayed) return;
    auto& Draw = BodyParts[Part];
    if (Draw.SplitPreview && Draw.SplitPreviewPoseRevision != Pose.Displayed->Revision &&
        UpdateAnatomyMeshPose(*Draw.SplitPreview, Pose.Displayed->Parts[Part].Surface, Draw.SplitPreviewTopology))
        Draw.SplitPreviewPoseRevision = Pose.Displayed->Revision;
}

void FAnatomyViewerRuntime::TogglePoseMode()
{
    if (!Pose.Rig) return;
    Pose.bMode = !Pose.bMode;
    Pose.Drag.Reset();
    UpdateViewportDragCursorPolicy();
    if (Pose.bMode)
    {
        CancelLightPlacement();
        SetCutGuideVisible(false);
        UpdatePoseScene(Data.Scenes[SceneIndex]);
    }
}

void FAnatomyViewerRuntime::SelectWholeBodyRotation()
{
    if (!Pose.Rig) return;
    SetPosePlaying(false);
    Pose.SelectedBone = Pose.Rig->Find(TEXT("root"));
    Pose.bRotateControls = true;
}

void FAnatomyViewerRuntime::DrawPoseOverlay(UCanvas& Canvas)
{
    if (bCutGuideVisible && BodyRoot)
    {
        const FTransform T = BodyRoot->GetComponentTransform();
        auto line = [&](FVector a, FVector b, FLinearColor color)
        {
            FVector2D A,B;
            if(Owner.ProjectWorldLocationToScreen(T.TransformPosition(100.*FVector(a.X,-a.Y,a.Z)),A) &&
               Owner.ProjectWorldLocationToScreen(T.TransformPosition(100.*FVector(b.X,-b.Y,b.Z)),B))
                Canvas.K2_DrawLine(A,B,2.f,color);
        };
        for(int32 I=0; I<Discs.Num(); ++I)
        {
            const auto& D=Discs[I];
            if(I!=SelectedDisc && D.Mode==EAnatomySectionMode::Off)continue;
            FVector N(D.Plane.normal.x,D.Plane.normal.y,D.Plane.normal.z), U,V;
            N.FindBestAxisVectors(U,V);
            auto circle=[&](int32 J){double A=UE_TWO_PI*J/64.;return D.Pivot+D.RadiusCm*.01*(U*FMath::Cos(A)+V*FMath::Sin(A));};
            if(I!=SelectedDisc && !D.bUnlimited)for(int32 J=0;J<64;++J)line(circle(J),circle(J+1),FLinearColor(.2f,.7f,.8f,.65f));
            FVector tip=D.Pivot+.09*N;
            line(D.Pivot,tip,FLinearColor::White);
            line(tip,tip-.018*N+.009*U,FLinearColor::White);
            line(tip,tip-.018*N-.009*U,FLinearColor::White);
            if(DiscFeedback.IsValidIndex(I))for(const auto& Loop:DiscFeedback[I].Outlines)
                for(int32 J=0;J<Loop.Num();J+=2)
                    line(Loop[J],Loop[(J+1)%Loop.Num()],FLinearColor(1.f,.68f,.16f));
        }
    }
    if (!Pose.Rig || !Pose.bMode || !BodyRoot || Pose.bPlaying || IsPlacingLight() || bCutGuideVisible) return;
    FAnatomyPoseGizmo::Draw(Owner, Canvas, BodyRoot->GetComponentTransform(), *Pose.Rig, Pose.Displayed.Get(),
        Pose.SelectedBone, Pose.bRotateControls && (!Pose.Drag || !Pose.Drag->RestAxis.IsNearlyZero()), Pose.bShowActionSkeleton);
}

void FAnatomyViewerRuntime::UpdatePoseDrag(FVector2D Cursor)
{
    auto& Drag = *Pose.Drag;
    if (!MovePoseDrag(Owner, Cursor, BodyRoot->GetComponentTransform(), *Pose.Rig, Drag, Pose.Desired)) return;
    if (!Drag.bChanged)
    {
        SavePoseUndo(Drag.StartPose);
        Drag.bChanged = true;
    }
    RequestPose();
}

bool FAnatomyViewerRuntime::HandlePoseInput(const FInputKeyEventArgs& Params)
{
    if (!Pose.Rig || !Pose.bMode || !Camera || !BodyRoot || IsPlacingLight() || bCutGuideVisible) return false;
    if (Params.Key == EKeys::Escape && Params.Event == IE_Pressed && Pose.Drag)
    {
        if (Pose.Drag->bChanged)
        {
            Pose.Desired = MoveTemp(Pose.Drag->StartPose);
            Pose.Undo.Pop();
            RequestPose();
        }
        Pose.Drag.Reset();
        return true;
    }
    if (Params.Key == EKeys::Z && Params.Event == IE_Pressed &&
        (Owner.IsInputKeyDown(EKeys::LeftControl) || Owner.IsInputKeyDown(EKeys::RightControl)))
    {
        UndoPose();
        return true;
    }
    if (Params.Key != EKeys::LeftMouseButton || Params.bIsTouchEvent || !Params.Viewport) return false;
    const FVector2D Cursor(Params.Viewport->GetMouseX(), Params.Viewport->GetMouseY());
    if (Params.Event == IE_Released && Pose.Drag)
    {
        UpdatePoseDrag(Cursor);
        Pose.Drag.Reset();
        SettlePose();
        return true;
    }
    if ((Params.Event != IE_Pressed && Params.Event != IE_DoubleClick) || Pose.bPlaying) return Pose.Drag.IsSet();
    const FTransform BodyTransform = BodyRoot->GetComponentTransform();
    FAnatomyPoseDrag Drag;
    if (!FAnatomyPoseGizmo::Pick(Owner, Cursor, BodyTransform, *Pose.Rig, Pose.Displayed.Get(), Pose.SelectedBone,
        Pose.bRotateControls, Drag.Bone, Drag.RestAxis, Drag.ScreenTangent, Drag.PixelsPerRadian,
        &Drag.RotationArc, &Drag.InitialArcAngle)) return false;
    Drag.CurrentArcAngle = Drag.InitialArcAngle;
    Pose.SelectedBone = Drag.Bone;
    Pose.bRotateControls = true;
    if (Drag.RestAxis.IsNearlyZero())
    {
        const FString& Id = Pose.Rig->Bones[Drag.Bone].Id;
        Drag.FixedEndpoint = AnatomyLimbPoleEndpoint(*Pose.Rig, Drag.Bone);
        if (Drag.FixedEndpoint == INDEX_NONE && Id != TEXT("pelvis") &&
            !Id.StartsWith(TEXT("hand_")) && !Id.StartsWith(TEXT("foot_"))) return true;
        Drag.StartGoal = Drag.LastGoal = Pose.Displayed ? Pose.Displayed->Bones[Drag.Bone].Head : Pose.Rig->Bones[Drag.Bone].Head;
        Drag.PlaneOrigin = BodyTransform.TransformPosition(FVector(Drag.LastGoal) * 100.);
        Drag.PlaneNormal = Camera->GetActorForwardVector();
        FVector Hit;
        if (!MouseOnPlane(Owner, Cursor, Drag.PlaneOrigin, Drag.PlaneNormal, Hit)) return true;
        Drag.OffsetFromHandle = Hit - Drag.PlaneOrigin;
    }
    Drag.StartCursor = Cursor;
    Drag.StartPose = Pose.Desired;
    Pose.Drag = MoveTemp(Drag);
    return true;
}

void FAnatomyViewerRuntime::SavePoseUndo()
{
    SavePoseUndo(Pose.Desired);
}

void FAnatomyViewerRuntime::SavePoseUndo(const FAnatomyPose& Before)
{
    if (Pose.Undo.Num() >= 30) Pose.Undo.RemoveAt(0);
    Pose.Undo.Add(Before);
}

void FAnatomyViewerRuntime::UndoPose()
{
    if (Pose.Undo.IsEmpty()) return;
    SetPosePlaying(false);
    Pose.Drag.Reset();
    Pose.Desired = Pose.Undo.Pop();
    RequestPose();
}

void FAnatomyViewerRuntime::ResetPose()
{
    if (!Pose.Rig || (Pose.Desired.bNeutral && !Pose.bPlaying)) return;
    SetPosePlaying(false);
    Pose.Drag.Reset();
    SavePoseUndo();
    Pose.Desired = NeutralPose(Pose.Rig->Bones.Num());
    Pose.Time = 0.;
    RequestPose();
}

void FAnatomyViewerRuntime::ResetSelectedJoint()
{
    if (!Pose.Desired.Rotations.IsValidIndex(Pose.SelectedBone)) return;
    SetPosePlaying(false);
    if (Pose.Desired.Rotations[Pose.SelectedBone].IsIdentity()) return;
    SavePoseUndo();
    SetAnatomyPoseRotation(*Pose.Rig, Pose.Desired, Pose.SelectedBone, FQuat4f::Identity);
    RequestPose();
}

FVector FAnatomyViewerRuntime::GetJointAngles() const
{
    if (!Pose.Rig || !Pose.Desired.Rotations.IsValidIndex(Pose.SelectedBone)) return FVector::ZeroVector;
    const FAnatomyRigBone& Bone = Pose.Rig->Bones[Pose.SelectedBone];
    const FQuat4f Rotation = Pose.Desired.Rotations[Pose.SelectedBone];
    if (Bone.Hinge.IsNearlyZero()) return FQuat(Rotation).Euler();
    if (!Bone.Id.StartsWith(TEXT("forearm"))) return FVector(AngleOnAxis(Rotation, Bone.Hinge), 0., 0.);
    const FVector3f Axis = (Bone.Tail - Bone.Head).GetSafeNormal();
    FQuat4f Swing, Roll;
    Rotation.ToSwingTwist(Axis, Swing, Roll);
    return FVector(AngleOnAxis(Swing, Bone.Hinge), AngleOnAxis(Roll, Axis), 0.);
}

void FAnatomyViewerRuntime::SetJointAngle(int32 Axis, float Degrees)
{
    if (!Pose.Rig || !Pose.Rig->Bones.IsValidIndex(Pose.SelectedBone) || Axis < 0 || Axis >= 3 || !FMath::IsFinite(Degrees)) return;
    SetPosePlaying(false);
    const FAnatomyRigBone& Bone = Pose.Rig->Bones[Pose.SelectedBone];
    FVector Angles = GetJointAngles();
    Angles[Axis] = FMath::Clamp(Degrees, -180.f, 180.f);
    FQuat4f Rotation;
    if (Bone.Hinge.IsNearlyZero())
    {
        Rotation = ClampAnatomyJoint(Bone, FQuat4f(FQuat::MakeFromEuler(Angles)));
    }
    else
    {
        if (Axis != 0 && (Axis != 1 || !Bone.Id.StartsWith(TEXT("forearm")))) return;
        const float Bend = FMath::Clamp(float(Angles.X), Bone.MinAngle, Bone.MaxAngle);
        Rotation = FQuat4f(Bone.Hinge, FMath::DegreesToRadians(Bend));
        if (Bone.Id.StartsWith(TEXT("forearm")))
        {
            const FVector3f RollAxis = (Bone.Tail - Bone.Head).GetSafeNormal();
            Rotation *= FQuat4f(RollAxis, FMath::DegreesToRadians(float(Angles.Y)));
        }
    }
    if (Pose.Desired.Rotations[Pose.SelectedBone].Equals(Rotation, 1.e-5f)) return;
    SetAnatomyPoseRotation(*Pose.Rig, Pose.Desired, Pose.SelectedBone, Rotation);
    RequestPose();
}

void FAnatomyViewerRuntime::BeginPoseImport()
{
    if (Pose.bImporting || !Pose.Rig) return;
    SetPosePlaying(false);
    const FString File = OpenAnimationFile();
    if (File.IsEmpty()) return;
    Pose.SourceNodes.Reset();
    Pose.SourceOverrides.Reset();
    Pose.DetectedBones.Reset();
    Pose.bMapping = false;
    ImportPoseFile(File);
}

void FAnatomyViewerRuntime::ImportPoseFile(const FString& File)
{
    if (Pose.bImporting || File.IsEmpty()) return;
    const FString Extension = FPaths::GetExtension(File).ToLower();
    if (Extension != TEXT("fbx") && Extension != TEXT("pep"))
    {
        Pose.Message = TEXT("请选择 FBX 或 PEP 文件");
        return;
    }
    const bool bPep = Extension == TEXT("pep");
    SetPosePlaying(false);
    Pose.bImporting = true;
    Pose.MotionFile = File;
    Pose.Message = bPep ? TEXT("正在读取 PEP 姿势") : TEXT("正在读取 FBX 动作");
    const TWeakObjectPtr<AAnatomyViewerController> Weak(&Owner);
    Async(EAsyncExecution::ThreadPool, [Weak, File, bPep, Overrides = Pose.SourceOverrides]
    {
        TArray<FAnatomyFbxClip> Clips;
        FString Error;
        FAnatomyFbxImportReport Report;
        bool bLoaded;
        if (bPep)
        {
            FAnatomyFbxClip PoseClip;
            bLoaded = LoadAnatomyPepPose(File, PoseClip, Error);
            if (bLoaded) Clips.Add(MoveTemp(PoseClip));
        }
        else bLoaded = LoadAnatomyFbxAnimations(File, Clips, Error, &Overrides, &Report);
        AsyncTask(ENamedThreads::GameThread, [Weak, bLoaded, bPep, Error = MoveTemp(Error),
            Clips = MoveTemp(Clips), Report = MoveTemp(Report)]() mutable
        {
            auto* Controller = Weak.Get();
            auto* Runtime = Controller ? Controller->GetViewer() : nullptr;
            if (!Runtime) return;
            auto& Motion = Runtime->Pose;
            Motion.bImporting = false;
            Motion.SourceNodes = MoveTemp(Report.AvailableNodes);
            Motion.DetectedBones = MoveTemp(Report.MappedBones);
            Motion.Message = Error;
            if (bLoaded)
            {
                Motion.Clips = MoveTemp(Clips);
                Motion.bMapping = false;
                for (uint8 Index = 0; !bPep && Index < uint8(EAnatomyHumanoidJoint::Count); ++Index)
                {
                    const auto Joint = EAnatomyHumanoidJoint(Index);
                    if (Joint == EAnatomyHumanoidJoint::MidSpine) continue;
                    if (Motion.Rig->Find(AnatomyHumanoidJointName(Joint)) != INDEX_NONE && !Motion.DetectedBones.Contains(Joint) &&
                        !Motion.SourceOverrides.Contains(Joint))
                    {
                        Motion.bMapping = true;
                        break;
                    }
                }
                Motion.Message = bPep ? FString::Printf(TEXT("已应用静态 PEP · %d 个关节"), Motion.Clips[0].Tracks.Num()) :
                    FString::Printf(TEXT("已导入 %d 段 FBX 动作"), Motion.Clips.Num());
                Runtime->SelectPoseClip(0);
                UE_LOG(LogTemp, Display, TEXT("ANATOMY_MOTION_IMPORTED format=%s clips=%d nodes=%d"),
                    bPep ? TEXT("PEP") : TEXT("FBX"), Motion.Clips.Num(), Motion.SourceNodes.Num());
            }
            else if (!Motion.SourceNodes.IsEmpty())
            {
                Motion.bMapping = true;
            }
        });
    });
}

void FAnatomyViewerRuntime::SelectPoseClip(int32 Index)
{
    if (!Pose.Clips.IsValidIndex(Index)) return;
    SetPosePlaying(false);
    SavePoseUndo();
    Pose.ClipIndex = Index;
    UpdatePoseScene(Data.Scenes[SceneIndex]);
    SamplePoseClip(0.);
}

void FAnatomyViewerRuntime::SamplePoseClip(double Time)
{
    if (!Pose.Clips.IsValidIndex(Pose.ClipIndex)) return;
    const auto& Clip = Pose.Clips[Pose.ClipIndex];
    Pose.Time = FMath::Clamp(Time, 0., Clip.DurationSeconds);
    const bool bOverlay = Clip.bIsPep && (Pose.PepApplication == EAnatomyPepApplication::Overlay ||
        (Pose.PepApplication == EAnatomyPepApplication::Automatic && !Clip.bFullPep));
    auto Input = bOverlay ? Pose.Desired : NeutralPose(Pose.Rig->Bones.Num());
    Input.bNeutral = false;
    if (!Clip.bIsPep) Input.Translation.Z = float(Clip.SamplePelvisHeightCm(Pose.Time) * .01);
    TArray<FString> Limited;
    for (const auto& Track : Clip.Tracks)
    {
        const int32 Bone = Pose.Rig->Find(AnatomyHumanoidJointName(Track.Joint));
        FQuat Rotation;
        if (Bone != INDEX_NONE && Clip.SampleRotation(Track.Joint, Pose.Time, Rotation))
        {
            const auto Delta = ToViewerBoneRotation(Rotation, *Pose.Rig);
            const auto& Spec = Pose.Rig->Bones[Bone];
            const FQuat4f Clamped = ClampAnatomyJoint(Spec, Delta);
            Input.Rotations[Bone] = Clamped;
            if (Clip.bIsPep && FMath::Abs(Delta.GetNormalized() | Clamped) < .99996f)
                Limited.Add(Spec.Label().ToString());
        }
    }
    if (Clip.bIsPep)
    {
        Pose.Message = FString::Printf(TEXT("%s · %d 个关节"), bOverlay ? TEXT("已叠加 PEP") : TEXT("已从站姿应用 PEP"),
            Clip.Tracks.Num());
        if (!Limited.IsEmpty()) Pose.Message += TEXT(" · 触发限位 ") + FString::Join(Limited, TEXT("、"));
    }
    Pose.Desired = MoveTemp(Input);
    RequestPose();
}

void FAnatomyViewerRuntime::SetPosePlaying(bool bPlaying)
{
    if (!Pose.Clips.IsValidIndex(Pose.ClipIndex) || Pose.bPlaying == bPlaying) return;
    if (bPlaying)
    {
        const double Duration = Pose.Clips[Pose.ClipIndex].DurationSeconds;
        if (Duration <= 0.) return;
        Pose.Drag.Reset();
        Pose.FrameIntervalAverage = 0.;
        Pose.LastPresented = 0.;
        Pose.bPlaying = true;
        Pose.PlaybackTime = Pose.Time >= Duration ? 0. : Pose.Time;
        SamplePoseClip(Pose.PlaybackTime);
    }
    else
    {
        Pose.bPlaying = false;
        ++Pose.Generation;
        if (Pose.Displayed)
        {
            Pose.Desired = Pose.DisplayedInput;
            Pose.Time = Pose.DisplayedTime;
            Pose.Presented = Pose.Requested;
            if (Pose.Displayed->bPreview) RequestPose();
            SettlePose();
        }
    }
}

void FAnatomyViewerRuntime::StepPoseClip(int32 Frames)
{
    SetPosePlaying(false);
    SamplePoseClip(Pose.Time + double(Frames) / 60.);
}

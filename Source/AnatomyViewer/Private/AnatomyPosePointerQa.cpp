#include "AnatomyRuntime.h"
#include "Widgets/SWindow.h"
#include "AnatomyPoseGizmo.h"
#include "AnatomyViewerMode.h"

#include "Components/SceneComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Framework/Application/SlateApplication.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "Input/Events.h"
#include "Layout/WidgetPath.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "Slate/SceneViewport.h"
#include "Widgets/SViewport.h"

namespace
{
enum class EPointerPhase : uint8 { Start, Press, Preview, Settle, Undo, Done };
enum class EPointerAction : uint8 { Press, Move, Release };

struct FPointerQa
{
    FString Output;
    EPointerPhase Phase = EPointerPhase::Start;
    TSharedRef<FJsonObject> Json = MakeShared<FJsonObject>();
    TSharedRef<FJsonObject> Gesture = MakeShared<FJsonObject>();
    double Started = FPlatformTime::Seconds();
    FVector2D Press = FVector2D::ZeroVector;
    FVector2D Midpoint = FVector2D::ZeroVector;
    FVector2D Release = FVector2D::ZeroVector;
    int32 Skin = INDEX_NONE;
    int32 Joint = INDEX_NONE;
    int64 InitialRevision = 0;
    bool bRotate = false;
    double HeldAmount = 0.;
    double InitialCutOffset = 0.;
    double ReleasedCutOffset = 0.;
    FVector InitialCutDirection = FVector::UpVector;
    TArray<FVector> Baseline;

    void Finish(FString Error = {})
    {
        Phase = EPointerPhase::Done;
        Json->SetBoolField(TEXT("passed"), Error.IsEmpty());
        Json->SetNumberField(TEXT("elapsed_seconds"), FPlatformTime::Seconds() - Started);
        if (!Error.IsEmpty()) Json->SetStringField(TEXT("error"), Error);
        FString Text;
        const auto Writer = TJsonWriterFactory<>::Create(&Text);
        if (FJsonSerializer::Serialize(Json, Writer))
            FFileHelper::SaveStringToFile(Text, *Output, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    }
};

TArray<FVector> SampleSkin(UProceduralMeshComponent& Skin)
{
    TArray<FVector> Samples;
    // Sample the same displayed vertex buffer in the neutral, held, released and restored poses.
    for (int32 Index = 0; Index < Skin.GetNumSections(); ++Index)
        if (const auto* Section = Skin.GetProcMeshSection(Index))
            for (int32 Vertex = 0; Vertex < Section->ProcVertexBuffer.Num(); Vertex += 64)
                Samples.Emplace(Section->ProcVertexBuffer[Vertex].Position);
    return Samples;
}

double MotionMm(const TArray<FVector>& Neutral, const TArray<FVector>& Current)
{
    if (Neutral.IsEmpty() || Neutral.Num() != Current.Num()) return -1.;
    double Max = 0.;
    for (int32 Index = 0; Index < Neutral.Num(); ++Index)
        Max = FMath::Max(Max, FVector::DistSquared(Neutral[Index], Current[Index]));
    return FMath::Sqrt(Max) * 10.;
}

FVector2D PixelRound(FVector2D Point)
{
    return FVector2D(FMath::RoundToInt(Point.X), FMath::RoundToInt(Point.Y));
}

bool RoutePointer(FSceneViewport& Viewport, EPointerAction Action, FVector2D Pixel, FVector2D Previous,
    FJsonObject& Json)
{
    const auto Widget = Viewport.GetViewportWidget().Pin();
    if (!Widget) return false;
    auto& Slate = FSlateApplication::Get();
    FWidgetPath Path;
    if (!Slate.GeneratePathToWidgetUnchecked(Widget.ToSharedRef(), Path)) return false;
    const FGeometry& Geometry = Path.Widgets.Last().Geometry;
    const FVector2D Scale = UE::Slate::Viewport::GetViewportLocalToPixelScale(Geometry, FVector2D(Viewport.GetSizeXY()));
    if (Scale.X <= 0. || Scale.Y <= 0.) return false;
    const auto Screen = [&Geometry, Scale](FVector2D ViewportPixel) {
        // A quarter pixel keeps flooring stable when Slate maps the synthetic event back to the viewport.
        return Geometry.LocalToAbsolute((ViewportPixel + FVector2D(.25, .25)) / Scale);
    };
    TSet<FKey> Buttons;
    if (Action != EPointerAction::Release) Buttons.Add(EKeys::LeftMouseButton);
    const FKey Button = Action == EPointerAction::Move ? EKeys::Invalid : EKeys::LeftMouseButton;
    const FPointerEvent Event(IPlatformInputDeviceMapper::Get().GetDefaultInputDevice(),
        FSlateApplication::CursorPointerIndex, Screen(Pixel), Screen(Previous), Buttons, Button, 0., FModifierKeysState());
    const FReply Reply = Action == EPointerAction::Press ? Viewport.OnMouseButtonDown(Geometry, Event) :
        Action == EPointerAction::Move ? Viewport.OnMouseMove(Geometry, Event) : Viewport.OnMouseButtonUp(Geometry, Event);
    if (Action == EPointerAction::Press)
        Json.SetBoolField(TEXT("press_used_high_precision_capture"), Reply.ShouldUseHighPrecisionMouse());
    Slate.ProcessReply(Path, Reply, &Path, &Event, Event.GetUserIndex());
    return Reply.IsEventHandled();
}
}

void FAnatomyViewerRuntime::TickPosePointerQa()
{
    static const FString Output = [] {
        FString File;
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPointerQA="), File);
        return File;
    }();
    if (Output.IsEmpty() || FPaths::IsRelative(Output)) return;
    static FPointerQa Qa;
    if (Qa.Phase == EPointerPhase::Done) return;
    Qa.Output = Output;
    UGameViewportClient* Client = GEngine ? GEngine->GameViewport : nullptr;
    FSceneViewport* Viewport = Client ? Client->GetGameViewport() : nullptr;
    const auto Fail = [&](const TCHAR* Error) {
        if (Viewport && Viewport->HasMouseCapture() && Pose.Drag)
            RoutePointer(*Viewport, EPointerAction::Release, Qa.Release, Qa.Midpoint, *Qa.Gesture);
        Qa.Finish(Error);
    };
    if (FPlatformTime::Seconds() - Qa.Started > 30.)
    {
        Qa.Json->SetNumberField(TEXT("timed_out_phase"), static_cast<int32>(Qa.Phase));
        Fail(TEXT("Timed out waiting for the viewport or a presented pointer pose"));
        return;
    }
    if (!Viewport || !FSlateApplication::IsInitialized() || !Camera || !BodyRoot || !Pose.Rig) return;
    const auto Settled = [this] {
        return Pose.Displayed && !Pose.Displayed->bPreview && Pose.Presented == Pose.Requested && !Pose.bEvaluating;
    };
    const auto MeasureGesture = [](const FAnatomyPose& Input) {
        if (!Qa.bRotate) return double(Input.Translation.Size()) * 1000.;
        return FMath::RadiansToDegrees(2. * FMath::Acos(FMath::Clamp(double(FMath::Abs(Input.Rotations[Qa.Joint].W)), 0., 1.)));
    };

    switch (Qa.Phase)
    {
    case EPointerPhase::Start:
    {
        if (!Viewport->GetViewportWidget().IsValid() || Viewport->GetSizeXY().GetMin() <= 0) return;
        if (bAutoQuality) SetQuality(Quality, false, false);
        SetSectionMode(EAnatomySectionMode::Off);
        float dpiTest = 0.f;
        if(Client->GetWindow() && FParse::Value(FCommandLine::Get(),TEXT("AnatomyPointerDpi="),dpiTest))
        {
            Client->GetWindow()->SetDPIScaleFactor(FMath::Clamp(dpiTest,1.f,2.f));
            Qa.Json->SetBoolField(TEXT("injected_window_dpi"),true);
        }
        Qa.Json->SetNumberField(TEXT("viewport_width"),Viewport->GetSizeXY().X);
        Qa.Json->SetNumberField(TEXT("viewport_height"),Viewport->GetSizeXY().Y);
        if(Client->GetWindow())Qa.Json->SetNumberField(TEXT("window_dpi_scale"),Client->GetWindow()->GetDPIScaleFactor());
        Qa.Json->SetBoolField(TEXT("camera_mode_hides_cursor"), Client->HideCursorDuringCapture());
        if (!Pose.bMode) TogglePoseMode();
        Pose.bRotateControls = false;
        Qa.Skin = Data.Parts.IndexOfByPredicate([](const FAnatomyPart& Part) { return Part.Kind == TEXT("skin"); });
        Qa.Joint = Pose.Rig->Find(TEXT("pelvis"));
        if (!BodyParts.IsValidIndex(Qa.Skin) || !BodyParts[Qa.Skin].Exterior || Qa.Joint == INDEX_NONE)
        {
            Fail(TEXT("Visible skin mesh or pelvis joint unavailable"));
            break;
        }
        Qa.Baseline = SampleSkin(*BodyParts[Qa.Skin].Exterior);
        Qa.InitialRevision = Pose.Presented;
        Pose.SelectedBone = Qa.Joint;
        SetSectionMode(EAnatomySectionMode::Cut);
        ChangePlane({0., 0., 1.}, .95, true);
        Qa.InitialCutOffset = Plane.offset;
        SetCutFollowPose(true);
        Qa.Phase = EPointerPhase::Press;
        break;
    }
    case EPointerPhase::Press:
    {
        if (Client->HideCursorDuringCapture())
        {
            Fail(TEXT("Pose mode still pins the absolute pointer during capture"));
            break;
        }
        Qa.Json->SetBoolField(TEXT("pose_mode_preserves_cursor"), true);
        Qa.Gesture = MakeShared<FJsonObject>();
        Qa.Json->SetObjectField(Qa.bRotate ? Pose.Rig->Bones[Qa.Joint].Id + TEXT("_rotation_ring") :
            FString(TEXT("pelvis_translation")), Qa.Gesture);
        const FTransform BodyTransform = BodyRoot->GetComponentTransform();
        const FVector3f Joint = Pose.Displayed ? Pose.Displayed->Bones[Qa.Joint].Head : Pose.Rig->Bones[Qa.Joint].Head;
        FVector2D Center;
        if (!Owner.ProjectWorldLocationToScreen(BodyTransform.TransformPosition(FVector(Joint) * 100.), Center))
        {
            Fail(TEXT("Could not project the visible joint handle in the viewport"));
            break;
        }
        Qa.Press = PixelRound(Center);
        FVector2D HeldOffset(52., -32.);
        FVector2D ReleasedOffset(100., -62.);
        if (Qa.bRotate)
        {
            // Locate a clear portion of the rendered ring. The actual hit and drag are routed below.
            double BestSensitivity = 0.;
            for (double Radius : {18., 26., 34., 42., 52., 64., 78., 90., 105., 120., 140., 160.})
            {
                for (int32 Step = 0; Step < 24; ++Step)
                {
                    const double Phase = Step * 2. * UE_PI / 24.;
                    const FVector2D Candidate = PixelRound(Center + Radius * FVector2D(FMath::Cos(Phase), FMath::Sin(Phase)));
                    int32 Bone = INDEX_NONE;
                    FVector3f Axis;
                    FVector2D Tangent;
                    double Sensitivity = 0.;
                    if (FAnatomyPoseGizmo::Pick(Owner, Candidate, BodyTransform, *Pose.Rig, Pose.Displayed.Get(),
                        Qa.Joint, true, Bone, Axis, Tangent, Sensitivity) &&
                        Bone == Qa.Joint && !Axis.IsNearlyZero() && Sensitivity > BestSensitivity)
                    {
                        Qa.Press = Candidate;
                        BestSensitivity = Sensitivity;
                        HeldOffset = Tangent * Sensitivity * .30;
                        ReleasedOffset = Tangent * Sensitivity * .60;
                    }
                }
            }
            if (BestSensitivity < 10.)
            {
                Fail(TEXT("Could not locate a usable head rotation ring"));
                break;
            }
        }
        Qa.Midpoint = PixelRound(Qa.Press + HeldOffset);
        Qa.Release = PixelRound(Qa.Press + ReleasedOffset);
        const FIntPoint Size = Viewport->GetSizeXY();
        if (Qa.Release.X < 0. || Qa.Release.X >= Size.X || Qa.Release.Y < 0. || Qa.Release.Y >= Size.Y)
        {
            Fail(TEXT("Projection put the drag outside the viewport"));
            break;
        }
        const bool bPress = RoutePointer(*Viewport, EPointerAction::Press, Qa.Press, Qa.Press, *Qa.Gesture);
        Qa.Gesture->SetBoolField(TEXT("captured_on_press"), Viewport->HasMouseCapture());
        if (!bPress || !Pose.Drag || Pose.Drag->Bone != Qa.Joint || !Viewport->HasMouseCapture() ||
            Qa.bRotate == Pose.Drag->RestAxis.IsNearlyZero())
        {
            Fail(TEXT("The actual viewport press did not capture the intended joint control"));
            break;
        }
        Qa.Phase = EPointerPhase::Preview;
        RoutePointer(*Viewport, EPointerAction::Move, Qa.Midpoint, Qa.Press, *Qa.Gesture);
        break;
    }
    case EPointerPhase::Preview:
        if (!Pose.Drag || !Viewport->HasMouseCapture())
        {
            Fail(TEXT("Viewport lost capture before mouse release"));
            break;
        }
        if (Pose.Displayed && Pose.Displayed->bPreview && Pose.Presented > Qa.InitialRevision &&
            BodyParts[Qa.Skin].ExteriorPoseRevision == Pose.Presented)
        {
            const double PreviewMotion = MotionMm(Qa.Baseline, SampleSkin(*BodyParts[Qa.Skin].Exterior));
            Qa.Gesture->SetNumberField(TEXT("held_visible_skin_motion_mm"), PreviewMotion);
            if (PreviewMotion < (Qa.bRotate ? .1 : 10.))
            {
                Fail(TEXT("Mouse move while held did not visibly move the model"));
                break;
            }
            Qa.HeldAmount = MeasureGesture(Pose.DisplayedInput);
            Qa.Gesture->SetNumberField(Qa.bRotate ? TEXT("held_rotation_degrees") : TEXT("held_translation_mm"), Qa.HeldAmount);
            if (!Qa.bRotate)
            {
                const double Shift = Plane.offset - Qa.InitialCutOffset;
                Qa.Gesture->SetNumberField(TEXT("held_cut_shift_mm"), Shift * 1000.);
                if (FMath::Abs(Shift) < .01 || !FMath::IsNearlyEqual(Shift, double(Pose.DisplayedInput.Translation.Z), 2.e-5))
                {
                    Fail(TEXT("The cut plane did not follow the displayed pelvis in the held pose"));
                    break;
                }
            }
            const bool bReleased = RoutePointer(*Viewport, EPointerAction::Release, Qa.Release, Qa.Midpoint, *Qa.Gesture);
            Qa.Gesture->SetBoolField(TEXT("released_viewport_capture"), !Viewport->HasMouseCapture());
            if (!bReleased || Pose.Drag || Viewport->HasMouseCapture())
            {
                Fail(TEXT("The actual viewport mouse release did not end the drag"));
                break;
            }
            Qa.Phase = EPointerPhase::Settle;
        }
        break;
    case EPointerPhase::Settle:
        if (!Settled()) break;
        if (const double Motion = MotionMm(Qa.Baseline, SampleSkin(*BodyParts[Qa.Skin].Exterior)); Motion >= (Qa.bRotate ? .1 : 10.))
        {
            Qa.Gesture->SetNumberField(TEXT("released_visible_skin_motion_mm"), Motion);
            const double Amount = MeasureGesture(Pose.DisplayedInput);
            Qa.Gesture->SetNumberField(Qa.bRotate ? TEXT("released_rotation_degrees") : TEXT("released_translation_mm"), Amount);
            if (Amount < Qa.HeldAmount + 5.)
            {
                Fail(TEXT("Release did not apply the last pointer position"));
                break;
            }
            if (!Qa.bRotate)
            {
                Qa.ReleasedCutOffset = Plane.offset;
                const double Shift = Qa.ReleasedCutOffset - Qa.InitialCutOffset;
                Qa.Gesture->SetNumberField(TEXT("released_cut_shift_mm"), Shift * 1000.);
                if (!FMath::IsNearlyEqual(Shift, double(Pose.DisplayedInput.Translation.Z), 2.e-5))
                {
                    Fail(TEXT("The cut plane did not follow the settled pelvis"));
                    break;
                }
                SetCutFollowPose(false);
            }
            else
            {
                const FVector Direction = ToUnrealVector(Plane.normal);
                const FVector Expected = FQuat(Pose.Displayed->Bones[Qa.Joint].Rotation).RotateVector(Qa.InitialCutDirection);
                const double Turn = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(
                    FVector::DotProduct(Direction, Qa.InitialCutDirection), -1., 1.)));
                Qa.Gesture->SetNumberField(TEXT("attached_cut_turn_deg"), Turn);
                if (Turn < 3. || !Direction.Equals(Expected, 1.e-5))
                {
                    Fail(TEXT("The cut normal did not turn with the selected joint"));
                    break;
                }
                SetCutFollowPose(false);
            }
            UndoPose();
            Qa.Phase = EPointerPhase::Undo;
        }
        else Fail(TEXT("Releasing the pointer lost the applied skin pose"));
        break;
    case EPointerPhase::Undo:
        if (!Settled()) break;
        if (const double Error = MotionMm(Qa.Baseline, SampleSkin(*BodyParts[Qa.Skin].Exterior)); Error >= 0. && Error < .1)
        {
            Qa.Gesture->SetNumberField(TEXT("visible_skin_after_undo_max_error_mm"), Error);
            if (!Qa.bRotate)
            {
                const bool bCutStayedFixed = FMath::IsNearlyEqual(Plane.offset, Qa.ReleasedCutOffset, 2.e-5);
                Qa.Gesture->SetBoolField(TEXT("unlocked_cut_stays_fixed_after_undo"), bCutStayedFixed);
                if (!bCutStayedFixed)
                {
                    Fail(TEXT("The unlocked cut plane moved when the pelvis returned to its initial pose"));
                    break;
                }
                SetSectionMode(EAnatomySectionMode::Off);
                FString JointName = TEXT("head");
                FParse::Value(FCommandLine::Get(), TEXT("AnatomyPointerJoint="), JointName);
                Qa.Joint = Pose.Rig->Find(JointName);
                if (Qa.Joint == INDEX_NONE)
                {
                    Fail(TEXT("Could not resolve the requested joint for the ring test"));
                    break;
                }
                Qa.InitialRevision = Pose.Presented;
                Qa.bRotate = Pose.bRotateControls = true;
                Pose.SelectedBone = Qa.Joint;
                ChangePlane({.42, -.32, .77}, 1.3, false);
                Qa.InitialCutDirection = ToUnrealVector(Plane.normal);
                SetCutFollowPose(true);
                Qa.Phase = EPointerPhase::Press;
                break;
            }
            TogglePoseMode();
            Qa.Json->SetBoolField(TEXT("restored_camera_cursor_policy"), Client->HideCursorDuringCapture());
            if (Client->HideCursorDuringCapture()) Qa.Finish();
            else Fail(TEXT("Exiting pose mode did not restore the camera capture policy"));
        }
        else Fail(TEXT("Undo did not restore the displayed skin"));
        break;
    case EPointerPhase::Done:
        break;
    }
}

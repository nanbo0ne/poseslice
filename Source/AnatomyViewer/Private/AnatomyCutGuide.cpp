#include "AnatomyRuntime.h"

#include "AnatomyCutGuideMath.h"
#include "AnatomyViewerMode.h"
#include "Camera/CameraActor.h"
#include "Components/SceneComponent.h"
#include "InputCoreTypes.h"
#include "Slate/SceneViewport.h"

namespace
{
constexpr int32 RingSegments = 48;

FVector ToAnatomyVector(const FVector& Unreal)
{
    return FVector(Unreal.X, -Unreal.Y, Unreal.Z);
}

FVector GuideAxis(int32 Axis)
{
    FVector Direction = FVector::ZeroVector;
    Direction[Axis] = Axis == 1 ? -1. : 1.;
    return Direction;
}

bool ProjectGuideRadius(const AAnatomyViewerController& Owner, const ACameraActor& Camera, FVector Center,
    double Scale, FVector2D& ScreenCenter, double& Radius)
{
    FVector2D Edge;
    if (!Owner.ProjectWorldLocationToScreen(Center, ScreenCenter) ||
        !Owner.ProjectWorldLocationToScreen(Center + Camera.GetActorRightVector() *
            (FAnatomyCutGuideVisuals::RingRadius * Scale), Edge)) return false;
    Radius = (Edge - ScreenCenter).Size();
    return Radius > 0.;
}
}

void FAnatomyViewerRuntime::SetCutGuideVisible(bool bVisible)
{
    if (bVisible == bCutGuideVisible) return;
    bCutGuideVisible = bVisible;
    GuideDrag.Reset();
    UpdateViewportDragCursorPolicy();
    if (!bVisible) CutGuideVisuals.Destroy();

}

FVector FAnatomyViewerRuntime::CutGuideAnchor() const
{
    const FVector Normal(Plane.normal.x, Plane.normal.y, Plane.normal.z);
    return CutPivot + (Plane.offset - FVector::DotProduct(CutPivot, Normal)) * Normal;
}

double FAnatomyViewerRuntime::CutGuideScale(FVector WorldAnchor) const
{
    return FMath::Clamp(FVector::Distance(Camera->GetActorLocation(), WorldAnchor) / 260., .25, 4.);
}

FQuat FAnatomyViewerRuntime::CutGuideFrame(const FQuat& BodyRotation) const
{
    const FVector Normal(Plane.normal.x, Plane.normal.y, Plane.normal.z);
    const FQuat Frame = anatomy_guide::PlaneFrame(Normal, anatomy_guide::XYZRotation(CutAngles));
    return BodyRotation * anatomy_guide::ReflectY(Frame);
}

int32 FAnatomyViewerRuntime::PickCutGuideRing(FVector2D Cursor, FVector Center, const FQuat& RingRotation,
    double Scale, FVector2D ScreenCenter, double RingPixelRadius, FAnatomyGuideDrag* Drag) const
{
    using FVisuals = FAnatomyCutGuideVisuals;
    const double PickRadius = FMath::Clamp(.16 * RingPixelRadius, 4., 8.);
    if ((Cursor - ScreenCenter).SizeSquared() > FMath::Square(1.12 * RingPixelRadius + PickRadius)) return INDEX_NONE;

    const FVector CameraForward = Camera->GetActorForwardVector();
    const FVector ViewDirection = (Center - Camera->GetActorLocation()).GetSafeNormal();
    const double Radius = FVisuals::RingRadius * Scale;
    const double Step = 2. * UE_DOUBLE_PI / RingSegments;
    int32 BestRing = INDEX_NONE;
    double BestScore = TNumericLimits<double>::Max();
    for (int32 Axis = 0; Axis < 3; ++Axis)
    {
        const FVector Normal = RingRotation.RotateVector(GuideAxis(Axis));
        const FVector Seed = FMath::Abs(Normal.Z) < .8 ? FVector::UpVector : FVector::RightVector;
        const FVector U = FVector::CrossProduct(Seed, Normal).GetSafeNormal();
        const FVector V = FVector::CrossProduct(Normal, U);
        FVector2D Points[RingSegments + 1];
        double Depths[RingSegments + 1];
        bool bProjected = true;
        for (int32 Index = 0; Index < RingSegments; ++Index)
        {
            const double Angle = Index * Step;
            const FVector Offset = Radius * (FMath::Cos(Angle) * U + FMath::Sin(Angle) * V);
            if (!Owner.ProjectWorldLocationToScreen(Center + Offset, Points[Index]))
            {
                bProjected = false;
                break;
            }
            Depths[Index] = FVector::DotProduct(CameraForward, Offset);
        }
        if (!bProjected) continue;
        Points[RingSegments] = Points[0];
        Depths[RingSegments] = Depths[0];

        int32 PickedSegment = INDEX_NONE;
        double PickedFraction = 0.;
        for (int32 Segment = 0; Segment < RingSegments; ++Segment)
        {
            double Fraction;
            const double Distance = FMath::Sqrt(anatomy_guide::SegmentDistanceSquared(
                Cursor, Points[Segment], Points[Segment + 1], Fraction));
            if (Distance > PickRadius) continue;
            const double Depth = FMath::Lerp(Depths[Segment], Depths[Segment + 1], Fraction);
            const double Score = Distance + .35 * Depth / Radius;
            if (Score >= BestScore) continue;
            BestRing = Axis;
            BestScore = Score;
            PickedSegment = Segment;
            PickedFraction = Fraction;
        }
        if (!Drag || PickedSegment == INDEX_NONE) continue;
        Drag->Ring = Axis;
        Drag->WorldAxis = Normal;
        Drag->RingStartAngle = (PickedSegment + PickedFraction) * Step;
        Drag->RingAngle = Drag->RingStartAngle;
        Drag->ScreenAxis = (Points[PickedSegment + 1] - Points[PickedSegment]).GetSafeNormal();
        Drag->RingPoints.Reset();
        // A nearly edge-on ring has two indistinguishable arcs. Use its signed tangent for that drag.
        if (FMath::Abs(FVector::DotProduct(Normal, ViewDirection)) >= .12 || Drag->ScreenAxis.IsNearlyZero())
            Drag->RingPoints.Append(Points, UE_ARRAY_COUNT(Points));
    }
    return BestRing;
}

bool FAnatomyViewerRuntime::BeginCutGuideDrag(FVector2D Cursor)
{
    const FTransform BodyPose = BodyRoot->GetComponentTransform();
    const FVector Anchor = CutGuideAnchor();
    const FVector WorldAnchor = BodyPose.TransformPosition(100. * ToAnatomyVector(Anchor));
    const double Scale = CutGuideScale(WorldAnchor);
    FAnatomyGuideDrag Candidate;
    Candidate.CutAnchor = Anchor;
    Candidate.WorldAnchor = WorldAnchor;
    Candidate.InitialNormal = FVector(Plane.normal.x, Plane.normal.y, Plane.normal.z);
    Candidate.InitialCutAngles = CutAngles;
    Candidate.BodyRotation = BodyPose.GetRotation();
    Candidate.StartCursor = Cursor;
    if (!ProjectGuideRadius(Owner, *Camera, WorldAnchor, Scale, Candidate.ScreenCenter, Candidate.RingPixelRadius)) return false;
    const FQuat RingRotation = CutGuideFrame(Candidate.BodyRotation);
    if (PickCutGuideRing(Cursor, WorldAnchor, RingRotation, Scale, Candidate.ScreenCenter, Candidate.RingPixelRadius, &Candidate) != INDEX_NONE)
    {
        GuideDrag = MoveTemp(Candidate);
        return true;
    }
    const double ArrowThreshold = FMath::Clamp(.39 * Candidate.RingPixelRadius, 8., 20.);
    double Closest = ArrowThreshold;
    for (int32 Axis = 0; Axis < 3; ++Axis)
    {
        const FVector Direction = BodyPose.TransformVectorNoScale(GuideAxis(Axis));
        FVector2D Start, Finish;
        if (!Owner.ProjectWorldLocationToScreen(WorldAnchor + FAnatomyCutGuideVisuals::ArrowStart * Scale * Direction, Start) ||
            !Owner.ProjectWorldLocationToScreen(WorldAnchor + FAnatomyCutGuideVisuals::ArrowEnd * Scale * Direction, Finish)) continue;
        const FVector2D Segment = Finish - Start;
        const double Length = Segment.Size();
        if (Length < 8.) continue;
        const FVector2D ScreenAxis = Segment / Length;
        const double T = FMath::Clamp(FVector2D::DotProduct(Cursor - Start, ScreenAxis), 0., Length);
        const double Distance = (Cursor - Start - ScreenAxis * T).Size();
        if (Distance >= Closest) continue;
        Closest = Distance;
        Candidate.Axis = Axis;
        Candidate.WorldAxis = Direction;
        Candidate.ScreenAxis = ScreenAxis;
        Candidate.CentimetersPerPixel = (FAnatomyCutGuideVisuals::ArrowEnd - FAnatomyCutGuideVisuals::ArrowStart) * Scale / Length;
    }
    if (Candidate.Axis == INDEX_NONE) return false;
    FVector RayOrigin, Ray;
    Candidate.bRayAxis = Owner.DeprojectScreenPositionToWorld(float(Cursor.X), float(Cursor.Y), RayOrigin, Ray) &&
        anatomy_guide::AxisParameter(RayOrigin, Ray, Candidate.WorldAnchor, Candidate.WorldAxis, Candidate.StartAlong);
    GuideDrag = MoveTemp(Candidate);
    return true;
}

void FAnatomyViewerRuntime::UpdateCutGuideDrag(FVector2D Cursor)
{
    if (!GuideDrag.IsSet() || Cursor.X < 0. || Cursor.Y < 0.) return;
    auto& Drag = *GuideDrag;
    if (Drag.Ring != INDEX_NONE)
    {
        if (Cursor.Equals(Drag.StartCursor, .01)) Drag.RingAngle = Drag.RingStartAngle;
        else if (Drag.RingPoints.IsEmpty())
        {
            const double TangentMove = FVector2D::DotProduct(Cursor - Drag.StartCursor, Drag.ScreenAxis);
            Drag.RingAngle = Drag.RingStartAngle + TangentMove / FMath::Max(1., Drag.RingPixelRadius);
        }
        else Drag.RingAngle = anatomy_guide::TrackRingAngle(Drag.RingPoints.GetData(), RingSegments, Cursor, Drag.RingAngle);

        const double Radians = Drag.RingAngle - Drag.RingStartAngle;
        const FQuat WorldDelta(Drag.WorldAxis, Radians);
        const FQuat BodyDelta = Drag.BodyRotation.Inverse() * WorldDelta * Drag.BodyRotation;
        const FQuat Delta = anatomy_guide::ReflectY(BodyDelta);
        const FVector Normal = Delta.RotateVector(Drag.InitialNormal).GetSafeNormal();
        CutAngles = FMath::IsNearlyZero(Radians, 1e-8) ? Drag.InitialCutAngles :
            anatomy_guide::XYZAngles(Delta * anatomy_guide::XYZRotation(Drag.InitialCutAngles));
        CutPivot = Drag.CutAnchor;
        if (!FVector(Plane.normal.x, Plane.normal.y, Plane.normal.z).Equals(Normal, 1.e-7))
            ChangePlane({Normal.X, Normal.Y, Normal.Z}, FVector::DotProduct(CutPivot, Normal), bEnabled);
        return;
    }
    double Movement = FVector2D::DotProduct(Cursor - Drag.StartCursor, Drag.ScreenAxis) * Drag.CentimetersPerPixel;
    double Along;
    FVector RayOrigin, Ray;
    if (Drag.bRayAxis && Owner.DeprojectScreenPositionToWorld(float(Cursor.X), float(Cursor.Y), RayOrigin, Ray) &&
        anatomy_guide::AxisParameter(RayOrigin, Ray, Drag.WorldAnchor, Drag.WorldAxis, Along)) Movement = Along - Drag.StartAlong;
    const FVector PreviousPivot = CutPivot;
    CutPivot = Drag.CutAnchor;
    CutPivot[Drag.Axis] += .01 * Movement;
    const FVector Normal(Plane.normal.x, Plane.normal.y, Plane.normal.z);
    const double Offset = FVector::DotProduct(CutPivot, Normal);
    if (!CutPivot.Equals(PreviousPivot, 1.e-5)) ChangePlane(Plane.normal, Offset, bEnabled);
}

bool FAnatomyViewerRuntime::HandleCutGuideInput(const FInputKeyEventArgs& Params)
{
    if (!bCutGuideVisible || !BodyRoot || !Camera || IsPlacingLight()) return false;
    if (Params.Key == EKeys::Escape && Params.Event == IE_Pressed && GuideDrag.IsSet())
    {
        GuideDrag.Reset();
        return true;
    }
    if (Params.Key != EKeys::LeftMouseButton || Params.bIsTouchEvent || !Params.Viewport) return false;
    const FVector2D Cursor(Params.Viewport->GetMouseX(), Params.Viewport->GetMouseY());
    if (Params.Event == IE_Pressed || Params.Event == IE_DoubleClick)
    {
        if (DiscFeedback.IsValidIndex(SelectedDisc))
        {
            const auto& F = DiscFeedback[SelectedDisc];
            if (F.Candidates.Num() > 1)
            {
                const FTransform T = BodyRoot->GetComponentTransform();
                int32 best = INDEX_NONE;
                double bestDistance = 24. * 24.;
                for (int32 I = 0; I < F.Outlines.Num(); ++I)
                {
                    const auto& Line = F.Outlines[I];
                    for (int32 J = 0; J < Line.Num(); ++J)
                    {
                        FVector2D A, B; double fraction;
                        if (!Owner.ProjectWorldLocationToScreen(T.TransformPosition(100. * ToAnatomyVector(Line[J])), A) ||
                            !Owner.ProjectWorldLocationToScreen(T.TransformPosition(100. * ToAnatomyVector(Line[(J+1)%Line.Num()])), B)) continue;
                        double dist = anatomy_guide::SegmentDistanceSquared(Cursor,A,B,fraction);
                        if (dist < bestDistance) { bestDistance = dist; best = I; }
                    }
                }
                if (F.Candidates.IsValidIndex(best))
                {
                    Discs[SelectedDisc].Choice = F.Candidates[best];
                    ChangePlane(Plane.normal, Plane.offset, bEnabled, true);
                    return true;
                }
            }
        }
        return BeginCutGuideDrag(Cursor);
    }
    if (GuideDrag.IsSet() && Params.Event == IE_Released)
    {
        UpdateCutGuideDrag(Cursor);
        GuideDrag.Reset();
        return true;
    }
    return GuideDrag.IsSet();
}

void FAnatomyViewerRuntime::TickCutGuide(const FSceneViewport* Viewport)
{
    if (!bCutGuideVisible || !BodyRoot || !Camera) return;
    if (GuideDrag.IsSet())
    {
        if (Viewport && Viewport->HasMouseCapture()) UpdateCutGuideDrag(FVector2D(Viewport->GetMouseX(), Viewport->GetMouseY()));
        else GuideDrag.Reset();
    }
    const FTransform BodyPose = BodyRoot->GetComponentTransform();
    const FVector WorldAnchor = BodyPose.TransformPosition(100. * ToAnatomyVector(CutGuideAnchor()));
    const FVector WorldNormal = BodyPose.TransformVectorNoScale(ToUnrealVector(Plane.normal));
    const FQuat BodyRotation = BodyPose.GetRotation();
    const FQuat RingRotation = CutGuideFrame(BodyRotation);
    const double Scale = CutGuideScale(WorldAnchor);
    int32 ActiveRing = GuideDrag.IsSet() ? GuideDrag->Ring : INDEX_NONE;
    if (!GuideDrag.IsSet() && Viewport && !IsPlacingLight())
    {
        const FVector2D Cursor(Viewport->GetMouseX(), Viewport->GetMouseY());
        FVector2D ScreenCenter;
        double Radius;
        if (Cursor.X >= 0. && Cursor.Y >= 0. && ProjectGuideRadius(Owner, *Camera, WorldAnchor, Scale, ScreenCenter, Radius))
            ActiveRing = PickCutGuideRing(Cursor, WorldAnchor, RingRotation, Scale, ScreenCenter, Radius);
    }
    const auto& Disc = Discs[SelectedDisc];
    CutGuideVisuals.Update(*Owner.GetWorld(), WorldAnchor, WorldNormal, BodyRotation, RingRotation, Scale,
        Disc.bUnlimited, Disc.RadiusCm, ActiveRing);
}

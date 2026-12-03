#include "AnatomyPoseGizmo.h"

#include "AnatomyPoseRig.h"
#include "Engine/Canvas.h"
#include "Engine/GameViewportClient.h"
#include "Engine/LocalPlayer.h"
#include "GameFramework/PlayerController.h"
#include "SceneView.h"
#include "Widgets/SWindow.h"

namespace
{
constexpr int32 RingSegments = 48;
constexpr double RingRadiusPixels = 70.;
constexpr double RingHitPixels = 12.;

const FLinearColor AxisColors[]{
    FLinearColor(.98f, .34f, .31f),
    FLinearColor(.30f, .88f, .49f),
    FLinearColor(.29f, .64f, 1.f)
};
const FLinearColor JointColor(.83f, .95f, 1.f);
const FLinearColor MoveColor(.26f, .74f, 1.f);
const FLinearColor BendColor(.40f, .96f, .70f);
const FLinearColor SelectedColor(1.f, .82f, .24f);
const FLinearColor OutlineColor(.022f, .035f, .054f);
const FLinearColor SkeletonColor(.39f, .82f, .95f);

struct FProjection
{
    FIntRect Rect;
    FMatrix ViewProjection;
    double Scale = 1.;

    bool Initialize(const APlayerController& Controller)
    {
        const ULocalPlayer* Player = Controller.GetLocalPlayer();
        if (!Player || !Player->ViewportClient || !Player->ViewportClient->Viewport) return false;

        FSceneViewProjectionData Data;
        if (!Player->GetProjectionData(Player->ViewportClient->Viewport, Data)) return false;
        Rect = Data.GetConstrainedViewRect();
        ViewProjection = Data.ComputeViewProjectionMatrix();
        const auto window = Player->ViewportClient->GetWindow();
        const double dpi = window ? window->GetDPIScaleFactor() : 1.;
        Scale = FMath::Max(dpi, FMath::Clamp(FMath::Min(Rect.Width() / 1920., Rect.Height() / 1080.), .90, 2.));
        return Rect.Width() > 0 && Rect.Height() > 0;
    }

    bool ScreenPoint(FVector World, FVector2D& Screen) const
    {
        return FSceneView::ProjectWorldToScreen(World, Rect, ViewProjection, Screen) &&
            FMath::IsFinite(Screen.X) && FMath::IsFinite(Screen.Y);
    }

    bool InView(FVector2D Screen) const
    {
        return Screen.X >= Rect.Min.X && Screen.X < Rect.Max.X &&
            Screen.Y >= Rect.Min.Y && Screen.Y < Rect.Max.Y;
    }
};

struct FJointMarker
{
    int32 Bone = INDEX_NONE;
    FVector2D Screen;
    float Radius = 0.f;
    int32 Priority = 0;
    bool bMove = false;
    bool bBend = false;
};

struct FRotationRing
{
    FVector3f RestAxis;
    int32 Color = 0;
    bool bTrackArc = false;
    TArray<FVector2D, TInlineAllocator<RingSegments + 1>> Points;
};

FAnatomyPosedBone PosedBone(const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 Index)
{
    return Frame && Frame->Bones.IsValidIndex(Index) ? Frame->Bones[Index] :
        FAnatomyPosedBone{Rig.Bones[Index].Head, FQuat4f::Identity};
}

FVector JointCenter(const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 Index)
{
    if (Rig.Bones[Index].Id == TEXT("root"))
        if (const int32 Pelvis = Rig.Find(TEXT("pelvis")); Pelvis != INDEX_NONE)
            return FVector(PosedBone(Rig, Frame, Pelvis).Head) * 100.;
    return FVector(PosedBone(Rig, Frame, Index).Head) * 100.;
}

bool IsMoveJoint(const FString& Id)
{
    return Id == TEXT("pelvis") || Id.StartsWith(TEXT("hand_")) || Id.StartsWith(TEXT("foot_"));
}

int32 RotationMarkerPriority(const FAnatomyRigBone& Bone)
{
    const auto& Id = Bone.Id;
    if (Id.Contains(TEXT("_twist_")) || Id.StartsWith(TEXT("patella_"))) return INDEX_NONE;
    if (Id.StartsWith(TEXT("vertebra_")) || Id.StartsWith(TEXT("cervical_")) ||
        Id.StartsWith(TEXT("eye_")) || Id == TEXT("root"))
        return 3;
    if ((Bone.Region.StartsWith(TEXT("hand_")) && !IsMoveJoint(Id)) || Id.StartsWith(TEXT("toe_"))) return 2;
    if (Id.StartsWith(TEXT("scapula_")) || Id.StartsWith(TEXT("clavicle_")) || Id == TEXT("jaw")) return 1;
    return 0;
}

bool ClipLinkToView(const FIntRect& Rect, FVector2D& From, FVector2D& To)
{
    const FVector2D Edge = To - From;
    double First = 0., Last = 1.;
    for (int32 Axis = 0; Axis < 2; ++Axis)
    {
        const double Min = Rect.Min[Axis], Max = Rect.Max[Axis];
        if (FMath::Abs(Edge[Axis]) <= UE_SMALL_NUMBER)
        {
            if (From[Axis] < Min || From[Axis] > Max) return false;
            continue;
        }
        const double A = (Min - From[Axis]) / Edge[Axis], B = (Max - From[Axis]) / Edge[Axis];
        First = FMath::Max(First, FMath::Min(A, B));
        Last = FMath::Min(Last, FMath::Max(A, B));
        if (First >= Last) return false;
    }
    To = From + Edge * Last;
    From += Edge * First;
    return true;
}

bool IsSkeletonJoint(const FAnatomyRigBone& Bone)
{
    const int32 Priority = RotationMarkerPriority(Bone);
    return Priority != INDEX_NONE && Priority < 3;
}

void DrawSkeletonLinks(UCanvas& Canvas, const FProjection& Projection, FVector2D Origin, const FTransform& Body,
    const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone)
{
    for (int32 Bone = 0; Bone < Rig.Bones.Num(); ++Bone)
    {
        const auto& Joint = Rig.Bones[Bone];
        if (!IsSkeletonJoint(Joint)) continue;

        // Hand controllers are parented to a twist follower. Draw the link to their nearest visible ancestor.
        int32 Parent = Joint.Parent;
        while (Rig.Bones.IsValidIndex(Parent) && !IsSkeletonJoint(Rig.Bones[Parent])) Parent = Rig.Bones[Parent].Parent;
        if (!Rig.Bones.IsValidIndex(Parent)) continue;

        FVector2D A, B;
        if (!Projection.ScreenPoint(Body.TransformPosition(JointCenter(Rig, Frame, Parent)), A) ||
            !Projection.ScreenPoint(Body.TransformPosition(JointCenter(Rig, Frame, Bone)), B)) continue;
        const bool bDetail = RotationMarkerPriority(Joint) == 2;
        const double MinLength = (bDetail ? 8. : 2.) * Projection.Scale;
        if (FVector2D::DistSquared(A, B) < FMath::Square(MinLength) || !ClipLinkToView(Projection.Rect, A, B)) continue;

        const bool bSelected = Bone == SelectedBone || Parent == SelectedBone;
        const float Thickness = float((bDetail ? 1.4 : 2.8) * Projection.Scale);
        Canvas.K2_DrawLine(A - Origin, B - Origin, Thickness + 2.f, OutlineColor);
        Canvas.K2_DrawLine(A - Origin, B - Origin, Thickness, bSelected ? SelectedColor : SkeletonColor);
    }
}

TArray<FJointMarker> ProjectJointMarkers(const FProjection& Projection, const FTransform& Body,
    const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone)
{
    TArray<FJointMarker> Candidates;
    for (int32 Index = 0; Index < Rig.Bones.Num(); ++Index)
    {
        const auto& Bone = Rig.Bones[Index];
        const int32 Priority = RotationMarkerPriority(Bone);
        if (Priority == INDEX_NONE) continue;
        const bool bSelected = SelectedBone == Index;
        if (!bSelected && Bone.Id == TEXT("root")) continue;

        const auto Posed = PosedBone(Rig, Frame, Index);
        FVector2D Screen;
        if (!Projection.ScreenPoint(Body.TransformPosition(JointCenter(Rig, Frame, Index)), Screen) ||
            !Projection.InView(Screen))
            continue;

        if (!bSelected && Priority >= 2)
        {
            const FVector3f End = Posed.Head + Posed.Rotation.RotateVector(Bone.Tail - Bone.Head);
            FVector2D Tail;
            const double MinLengthPixels = (Priority == 2 ? 10. : 22.) * Projection.Scale;
            if (!Projection.ScreenPoint(Body.TransformPosition(FVector(End) * 100.), Tail) ||
                FVector2D::DistSquared(Tail, Screen) < FMath::Square(MinLengthPixels))
                continue;
        }
        const bool bMove = IsMoveJoint(Bone.Id);
        const bool bBend = AnatomyLimbPoleEndpoint(Rig, Index) != INDEX_NONE;
        const float Radius = float(Projection.Scale * (bSelected ? 12. : bMove || bBend ? 10. : Priority >= 2 ? 4.5 : 7.5));
        Candidates.Add({Index, Screen, Radius, bSelected ? -2 : bMove || bBend ? -1 : Priority, bMove, bBend});
    }
    Candidates.StableSort([](const FJointMarker& A, const FJointMarker& B) { return A.Priority < B.Priority; });
    TArray<FJointMarker> Markers;
    for (const auto& Candidate : Candidates)
    {
        if (!Markers.ContainsByPredicate([&](const FJointMarker& Existing) {
            return FVector2D::DistSquared(Existing.Screen, Candidate.Screen) <
                FMath::Square(double(Existing.Radius + Candidate.Radius) * .82);
        }))
            Markers.Add(Candidate);
    }
    return Markers;
}

TArray<FRotationRing, TInlineAllocator<3>> ProjectRotationRings(const FProjection& Projection,
    const FTransform& Body, const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone)
{
    TArray<FRotationRing, TInlineAllocator<3>> Rings;
    if (!Rig.Bones.IsValidIndex(SelectedBone)) return Rings;
    const auto& Bone = Rig.Bones[SelectedBone];
    if (RotationMarkerPriority(Bone) == INDEX_NONE) return Rings;

    const auto Posed = PosedBone(Rig, Frame, SelectedBone);
    const FVector Center = Body.TransformPosition(JointCenter(Rig, Frame, SelectedBone));
    FVector2D ScreenCenter;
    if (!Projection.ScreenPoint(Center, ScreenCenter)) return Rings;

    const FMatrix Inverse = Projection.ViewProjection.Inverse();
    FVector RayOrigin, RayDirection, OffsetOrigin, OffsetDirection;
    FSceneView::DeprojectScreenToWorld(ScreenCenter, Projection.Rect, Inverse, RayOrigin, RayDirection);
    FSceneView::DeprojectScreenToWorld(ScreenCenter + FVector2D(RingRadiusPixels * Projection.Scale, 0.), Projection.Rect,
        Inverse, OffsetOrigin, OffsetDirection);
    const double Angle = FVector::DotProduct(RayDirection, OffsetDirection);
    if (FMath::Abs(Angle) <= UE_SMALL_NUMBER) return Rings;
    const FVector Offset = OffsetOrigin + OffsetDirection *
        (FVector::DotProduct(Center - OffsetOrigin, RayDirection) / Angle);
    const double Radius = FVector::Dist(Center, Offset);
    if (!FMath::IsFinite(Radius) || Radius <= UE_SMALL_NUMBER) return Rings;

    const auto AddRing = [&](FVector3f RestAxis, int32 Color)
    {
        const FVector Axis = Body.TransformVectorNoScale(FVector(Posed.Rotation.RotateVector(RestAxis))).GetSafeNormal();
        if (Axis.IsNearlyZero()) return;
        FVector U, V;
        Axis.FindBestAxisVectors(U, V);
        // Keep positive angular travel aligned with FQuat(RestAxis, Angle).
        V = FVector::CrossProduct(Axis, U);
        FRotationRing Ring;
        Ring.RestAxis = RestAxis;
        Ring.Color = Color;
        Ring.bTrackArc = FMath::Abs(FVector::DotProduct(RayDirection, Axis)) >= .22;
        for (int32 Index = 0; Index <= RingSegments; ++Index)
        {
            const double Phase = 2. * UE_PI * Index / RingSegments;
            FVector2D Screen;
            if (!Projection.ScreenPoint(Center + Radius * (FMath::Cos(Phase) * U + FMath::Sin(Phase) * V), Screen))
                return;
            Ring.Points.Add(Screen);
        }
        Rings.Add(MoveTemp(Ring));
    };

    if (Bone.Hinge.IsNearlyZero())
    {
        AddRing(FVector3f::XAxisVector, 0);
        AddRing(FVector3f::YAxisVector, 1);
        AddRing(FVector3f::ZAxisVector, 2);
    }
    else
    {
        AddRing(Bone.Hinge.GetSafeNormal(), 0);
        if (Bone.Id.StartsWith(TEXT("forearm_")))
            AddRing((Bone.Tail - Bone.Head).GetSafeNormal(), 2);
    }
    return Rings;
}

void DrawJointDot(UCanvas& Canvas, FVector2D Center, const FJointMarker& Marker, bool bSelected)
{
    const FLinearColor Color = bSelected ? SelectedColor : Marker.bMove ? MoveColor : Marker.bBend ? BendColor : JointColor;
    const int32 Sides = Marker.bBend ? 4 : 18;
    const double Radius = Marker.Radius;
    Canvas.K2_DrawPolygon(nullptr, Center, FVector2D(Radius + 2.), Sides, OutlineColor);
    Canvas.K2_DrawPolygon(nullptr, Center, FVector2D(Radius), Sides, Color);
    if (Marker.bMove || Marker.bBend || bSelected)
    {
        const double Half = Radius * .47;
        Canvas.K2_DrawLine(Center - FVector2D(Half, 0.), Center + FVector2D(Half, 0.), 2.f, OutlineColor);
        Canvas.K2_DrawLine(Center - FVector2D(0., Half), Center + FVector2D(0., Half), 2.f, OutlineColor);
    }
}
}

void FAnatomyPoseGizmo::Draw(APlayerController& Controller, UCanvas& Canvas, const FTransform& Body,
    const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone, bool bRotate, bool bShowSkeleton)
{
    FProjection Projection;
    if (!Projection.Initialize(Controller)) return;

    // The HUD already renders with a view-rect offset. Hit tests use absolute viewport pixels.
    const FVector2D Origin(Canvas.SceneView ? Canvas.SceneView->UnscaledViewRect.Min : FIntPoint::ZeroValue);
    if (bShowSkeleton) DrawSkeletonLinks(Canvas, Projection, Origin, Body, Rig, Frame, SelectedBone);
    if (bRotate)
    {
        for (const auto& Ring : ProjectRotationRings(Projection, Body, Rig, Frame, SelectedBone))
        {
            for (int32 Index = 1; Index < Ring.Points.Num(); ++Index)
                Canvas.K2_DrawLine(Ring.Points[Index - 1] - Origin, Ring.Points[Index] - Origin, 4.f, OutlineColor);
            for (int32 Index = 1; Index < Ring.Points.Num(); ++Index)
                Canvas.K2_DrawLine(Ring.Points[Index - 1] - Origin, Ring.Points[Index] - Origin, 2.f, AxisColors[Ring.Color]);
        }
    }

    for (const auto& Marker : ProjectJointMarkers(Projection, Body, Rig, Frame, SelectedBone))
        DrawJointDot(Canvas, Marker.Screen - Origin, Marker, Marker.Bone == SelectedBone);
}

bool FAnatomyPoseGizmo::Pick(APlayerController& Controller, FVector2D Cursor, const FTransform& Body,
    const FAnatomyRig& Rig, const FAnatomyPoseFrame* Frame, int32 SelectedBone, bool bRotate,
    int32& OutBone, FVector3f& OutRestAxis, FVector2D& OutCursorTangent, double& OutPixelsPerRadian,
    TArray<FVector2D>* OutArc, double* OutArcAngle)
{
    OutBone = INDEX_NONE;
    OutRestAxis = FVector3f::ZeroVector;
    OutCursorTangent = FVector2D::ZeroVector;
    OutPixelsPerRadian = 0.;
    FProjection Projection;
    if (!Projection.Initialize(Controller) || !Projection.InView(Cursor)) return false;

    double NearestMarker = TNumericLimits<double>::Max();
    double MarkRadius = 0.;
    const auto Markers = ProjectJointMarkers(Projection, Body, Rig, Frame, SelectedBone);
    for (const auto& Marker : Markers)
    {
        const double Distance = FVector2D::DistSquared(Marker.Screen, Cursor);
        if (Distance >= NearestMarker || Distance > FMath::Square(Marker.Radius + 8. * Projection.Scale)) continue;
        NearestMarker = Distance;
        OutBone = Marker.Bone;
        MarkRadius = Marker.Radius;
    }

    // Direct clicks select the marked joint. Nearby clicks can instead grab a ring.
    if (!bRotate || (OutBone != INDEX_NONE && NearestMarker <= FMath::Square(MarkRadius))) return OutBone != INDEX_NONE;

    double NearestRing = FMath::Min(FMath::Square(RingHitPixels * Projection.Scale), NearestMarker);
    for (const auto& Ring : ProjectRotationRings(Projection, Body, Rig, Frame, SelectedBone))
    {
        for (int32 Index = 1; Index < Ring.Points.Num(); ++Index)
        {
            const FVector2D Start = Ring.Points[Index - 1];
            const FVector2D Edge = Ring.Points[Index] - Start;
            const double EdgeLengthSquared = Edge.SizeSquared();
            if (EdgeLengthSquared < .04) continue;
            const double Fraction = FMath::Clamp(FVector2D::DotProduct(Cursor - Start, Edge) / EdgeLengthSquared, 0., 1.);
            const double Distance = FVector2D::DistSquared(Cursor, Start + Edge * Fraction);
            if (Distance >= NearestRing) continue;
            const double Length = FMath::Sqrt(EdgeLengthSquared);
            NearestRing = Distance;
            OutBone = SelectedBone;
            OutRestAxis = Ring.RestAxis;
            OutCursorTangent = Edge / Length;
            OutPixelsPerRadian = FMath::Clamp(Length * RingSegments / (2. * UE_PI), 18. * Projection.Scale, 82. * Projection.Scale);
            if (OutArc && OutArcAngle)
            {
                OutArc->Reset();
                if (Ring.bTrackArc)
                {
                    OutArc->Append(Ring.Points.GetData(), Ring.Points.Num());
                    *OutArcAngle = (Index - 1 + Fraction) * (2. * UE_PI / RingSegments);
                }
            }
        }
    }
    return OutBone != INDEX_NONE;
}

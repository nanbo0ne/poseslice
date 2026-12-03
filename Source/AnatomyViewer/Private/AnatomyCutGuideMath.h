#pragma once

#include "Math/NumericLimits.h"
#include "Math/Quat.h"
#include "Math/RotationMatrix.h"
#include "Math/UnrealMathUtility.h"
#include "Math/Vector.h"
#include "Math/Vector2D.h"

namespace anatomy_guide
{
inline bool AxisParameter(FVector RayOrigin, FVector RayDirection, FVector Origin, FVector Axis, double& Along)
{
    if (RayOrigin.ContainsNaN() || RayDirection.ContainsNaN() || Origin.ContainsNaN() || Axis.ContainsNaN()) return false;
    const FVector Ray = RayDirection.GetSafeNormal();
    const FVector Line = Axis.GetSafeNormal();
    if (Ray.IsNearlyZero() || Line.IsNearlyZero()) return false;

    const double Alignment = FVector::DotProduct(Line, Ray);
    const double Denominator = 1. - Alignment * Alignment;
    if (Denominator <= 1e-4) return false;

    const FVector Separation = RayOrigin - Origin;
    const double LineProjection = FVector::DotProduct(Separation, Line);
    const double RayProjection = FVector::DotProduct(Separation, Ray);
    const double Closest = (LineProjection - Alignment * RayProjection) / Denominator;
    const double RayDistance = Alignment * Closest - RayProjection;
    // If the infinite lines meet behind the ray, use its endpoint instead.
    const double Result = RayDistance < 0. ? LineProjection : Closest;
    if (!FMath::IsFinite(Result)) return false;
    Along = Result;
    return true;
}

inline double SegmentDistanceSquared(FVector2D Cursor, FVector2D A, FVector2D B, double& Fraction)
{
    const FVector2D Segment = B - A;
    const double LengthSquared = Segment.SizeSquared();
    Fraction = LengthSquared > 1e-8 ?
        FMath::Clamp(FVector2D::DotProduct(Cursor - A, Segment) / LengthSquared, 0., 1.) : 0.;
    return (Cursor - A - Fraction * Segment).SizeSquared();
}

inline double TrackRingAngle(const FVector2D* Points, int32 Segments, FVector2D Cursor, double Previous)
{
    if (!Points || Segments < 3) return Previous;
    const double Step = 2. * UE_DOUBLE_PI / Segments;
    double Nearest = Previous;
    double NearestDistance = TNumericLimits<double>::Max();
    for (int32 Segment = 0; Segment < Segments; ++Segment)
    {
        double Fraction;
        const double Distance = SegmentDistanceSquared(Cursor, Points[Segment], Points[Segment + 1], Fraction);
        if (Distance >= NearestDistance) continue;
        NearestDistance = Distance;
        Nearest = Previous + FMath::UnwindRadians((Segment + Fraction) * Step - Previous);
    }

    // Distinct arcs can overlap on screen. Only break ties between separate branches.
    double Angle = Nearest;
    const double AmbiguousDistance = FMath::Square(FMath::Sqrt(NearestDistance) + .85);
    for (int32 Segment = 0; Segment < Segments; ++Segment)
    {
        double Fraction;
        const double Distance = SegmentDistanceSquared(Cursor, Points[Segment], Points[Segment + 1], Fraction);
        if (Distance > AmbiguousDistance) continue;
        const double Candidate = Previous + FMath::UnwindRadians((Segment + Fraction) * Step - Previous);
        if (FMath::Abs(FMath::UnwindRadians(Candidate - Nearest)) > 2. * Step &&
            FMath::Abs(Candidate - Previous) < FMath::Abs(Angle - Previous)) Angle = Candidate;
    }
    return Angle;
}

inline FQuat XYZRotation(FVector Angles)
{
    if (Angles.ContainsNaN()) return FQuat::Identity;
    const FQuat X(FVector::ForwardVector, FMath::DegreesToRadians(Angles.X));
    const FQuat Y(FVector::RightVector, FMath::DegreesToRadians(Angles.Y));
    const FQuat Z(FVector::UpVector, FMath::DegreesToRadians(Angles.Z));
    return (Z * Y * X).GetNormalized();
}

inline FQuat ReflectY(const FQuat& Rotation)
{
    return FQuat(-Rotation.X, Rotation.Y, -Rotation.Z, Rotation.W);
}

inline FQuat PlaneFrame(FVector Normal, const FQuat& Rotation)
{
    const FVector BaseNormal = Rotation.UnrotateVector(Normal).GetSafeNormal();
    // The same projected tangent serves either retained side, so flipping leaves the ring paths in place.
    const FVector Tangent = FMath::Abs(BaseNormal.X) < .999 ? FVector::ForwardVector : FVector::RightVector;
    const FQuat Base = FRotationMatrix::MakeFromZX(BaseNormal, Tangent).ToQuat();
    return (Rotation * Base).GetNormalized();
}

inline FVector XYZAngles(const FQuat& Rotation)
{
    if (Rotation.ContainsNaN()) return FVector::ZeroVector;
    const FQuat Unit = Rotation.GetNormalized();
    const FVector X = Unit.RotateVector(FVector::ForwardVector);
    const FVector Y = Unit.RotateVector(FVector::RightVector);
    const FVector Z = Unit.RotateVector(FVector::UpVector);
    const double CosY = FMath::Sqrt(X.X * X.X + X.Y * X.Y);
    const double AngleY = FMath::Atan2(-X.Z, CosY);
    // At either pole the X and Z rotations are coupled. Keep the combined rotation in X.
    const bool bSingular = CosY <= 1e-8;
    const double AngleX = bSingular ? FMath::Atan2(-Z.Y, Y.Y) : FMath::Atan2(Y.Z, Z.Z);
    const double AngleZ = bSingular ? 0. : FMath::Atan2(X.Y, X.X);
    return FVector(FMath::RadiansToDegrees(AngleX), FMath::RadiansToDegrees(AngleY), FMath::RadiansToDegrees(AngleZ));
}
} // namespace anatomy_guide

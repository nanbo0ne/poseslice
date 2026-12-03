#include "AnatomyHipFold.h"
#include "AnatomyPoseRig.h"
#include "AnatomyRuntime.h"
#include "Async/ParallelFor.h"

namespace
{
constexpr float XStart = .015f, XStep = .015f;
constexpr float ZStart = .797f, ZStep = .008f;
constexpr float AbdominalReturnClearance = .001f;
}

bool FAnatomyThighPatch::ContainsRestFace(FVector3f Center, FVector3f Hip, float Side)
{
    const float Shaft = Hip.Z - Center.Z;
    return Side * Center.X > .018f && Shaft > .055f && Shaft < .40f && Center.Y > -.065f;
}

void FAnatomyThighPatch::Add(FIntVector T, const TArray<FVector3f>& Positions)
{
    FBox3f Bounds(ForceInit);
    Bounds += Positions[T.X]; Bounds += Positions[T.Y]; Bounds += Positions[T.Z];
    const auto& A = Positions[T.X]; const auto& B = Positions[T.Y]; const auto& C = Positions[T.Z];
    const auto Outward = FVector3f::CrossProduct(C - A, B - A);
    if (Outward.SizeSquared() >= 1.e-18f) Faces.Add({A, B, C, Outward, Bounds});
}

float FAnatomyThighPatch::Clearance(FVector3f P) const
{
    float Best = TNumericLimits<float>::Max();
    float Sign = 0.f;
    for (const auto& Face : Faces)
    {
        if (Face.Bounds.ComputeSquaredDistanceToPoint(P) >= Best) continue;
        const FVector3f Delta = P - FVector3f(FMath::ClosestPointOnTriangleToPoint(FVector(P), FVector(Face.A), FVector(Face.B), FVector(Face.C)));
        const float D2 = Delta.SizeSquared();
        if (D2 >= Best) continue;
        Best = D2;
        Sign = Delta.Dot(Face.Outward) >= 0.f ? 1.f : -1.f;
    }
    return Sign * FMath::Sqrt(Best);
}

FVector3f FAnatomyThighPatch::CompressionOffset(FVector3f Point, FVector3f Outward) const
{
    float Best = FMath::Square(.024f);
    FVector3f Offset = FVector3f::ZeroVector;
    for (const auto& Face : Faces)
    {
        if (Face.Bounds.ComputeSquaredDistanceToPoint(Point) >= Best) continue;
        const FVector3f Normal = Face.Outward.GetSafeNormal(1.e-18f);
        const float Opposed = -Outward.Dot(Normal);
        if (Opposed < .32f) continue;
        const FVector3f Closest(FMath::ClosestPointOnTriangleToPoint(FVector(Point), FVector(Face.A), FVector(Face.B), FVector(Face.C)));
        const FVector3f Delta = Point - Closest;
        const float Distance = Delta.SizeSquared();
        if (Distance >= Best) continue;
        const float Gap = Delta.Dot(Normal);
        // Edge-on matches can be close without describing the space between the two sheets.
        if (FMath::Square(Gap) < .32f * Distance) continue;
        Best = Distance;
        const float Depth = FMath::Clamp(-Gap, 0.f, .016f);
        Offset = Normal * (Depth * FMath::SmoothStep(.32f, .73f, Opposed) *
            (1.f - FMath::SmoothStep(.014f, .024f, FMath::Sqrt(Distance))));
    }
    return Offset;
}

void FAnatomyHipFold::Build(const TArray<FCutPartData>& Parts, const FAnatomyRig& Rig)
{
    const auto& Skin = Parts[Rig.SkinPart].Exterior.mesh;
    Pelvis = Rig.Find(TEXT("pelvis"));
    for (int32 Index = 0; Index < 2; ++Index)
    {
        auto& Side = Sides[Index];
        Side.Points.Reset();
        Side.ThighFaces.Reset();
        Side.FrontThighFaces.Reset();
        Side.WallFaces.Reset();
        Side.FrontThighVertices.Reset();
        Side.WallVertices.Reset();
        Side.CreaseMaps.Reset();
        Side.Samples.Init(FSample{}, Columns * Rows);
        Side.Femur = Rig.Find(Index == 0 ? TEXT("thigh_r") : TEXT("thigh_l"));
        if (Side.Femur == INDEX_NONE || Pelvis == INDEX_NONE) continue;
        const float Sign = Index == 0 ? -1.f : 1.f;
        const auto Grid = [Sign](FVector3f P) { return FVector2f((Sign * P.X - XStart) / XStep, (P.Z - ZStart) / ZStep); };
        // Project the neutral exterior onto X/Z once. Keep the foremost triangle for each sample.
        for (const auto& Face : Skin.triangles)
        {
            const auto& T = Face.indices;
            const FVector3f A = AnatomyToPosePoint(Skin.vertices[T[0]].position);
            const FVector3f B = AnatomyToPosePoint(Skin.vertices[T[1]].position);
            const FVector3f C = AnatomyToPosePoint(Skin.vertices[T[2]].position);
            const FVector3f Mid = (A + B + C) / 3.f;
            if (FAnatomyThighPatch::ContainsRestFace(Mid, Rig.Bones[Side.Femur].Head, Sign))
                Side.ThighFaces.Emplace(T[0], T[1], T[2]);
            const float Lateral = Sign * Mid.X;
            const float Axial = Mid.Z - Rig.Bones[Side.Femur].Head.Z;
            if (Lateral > .026f && Lateral < .221f && Mid.Y > .016f)
            {
                if (Axial > -.24f && Axial < -.044f) Side.FrontThighFaces.Emplace(T[0], T[1], T[2]);
                if (Axial > .007f && Axial < .171f) Side.WallFaces.Emplace(T[0], T[1], T[2]);
            }
            const FVector2f UV = Grid(A), Buv = Grid(B), Cuv = Grid(C);
            const FVector2f AB = Buv - UV, AC = Cuv - UV;
            const float Det = AB.X * AC.Y - AB.Y * AC.X;
            if (FMath::Abs(Det) < 1.e-7f) continue;
            const int32 LastX = FMath::Min(Columns - 1, FMath::FloorToInt(FMath::Max3(UV.X, Buv.X, Cuv.X)));
            const int32 LastZ = FMath::Min(Rows - 1, FMath::FloorToInt(FMath::Max3(UV.Y, Buv.Y, Cuv.Y)));
            for (int32 X = FMath::Max(0, FMath::CeilToInt(FMath::Min3(UV.X, Buv.X, Cuv.X))); X <= LastX; ++X)
                for (int32 Z = FMath::Max(0, FMath::CeilToInt(FMath::Min3(UV.Y, Buv.Y, Cuv.Y))); Z <= LastZ; ++Z)
                {
                    const FVector2f Offset = FVector2f(X, Z) - UV;
                    const float U = (Offset.X * AC.Y - Offset.Y * AC.X) / Det;
                    const float V = (AB.X * Offset.Y - AB.Y * Offset.X) / Det;
                    if (U < 0.f || V < 0.f || U + V > 1.f) continue;
                    const FVector3f Rest = A + U * (B - A) + V * (C - A);
                    auto& Sample = Side.Samples[X * Rows + Z];
                    if (Sample.Triangle.X == INDEX_NONE || Rest.Y > Sample.Rest.Y)
                        Sample = {FIntVector(T[0], T[1], T[2]), FVector3f(1.f - U - V, U, V), Rest};
                }
        }
        const auto CollectVertices = [](const TArray<FIntVector>& Faces, TArray<int32>& Out) {
            TSet<int32> Seen;
            for (const auto& T : Faces) { Seen.Add(T.X); Seen.Add(T.Y); Seen.Add(T.Z); }
            Out = Seen.Array();
        };
        CollectVertices(Side.FrontThighFaces, Side.FrontThighVertices);
        CollectVertices(Side.WallFaces, Side.WallVertices);
        for (int32 I = 0; I < int32(Skin.vertices.size()); ++I)
        {
            const FVector3f P = AnatomyToPosePoint(Skin.vertices[I].position);
            const float X = Sign * P.X;
            const float Mask = FMath::SmoothStep(.025f,.055f,X) * (1.f - FMath::SmoothStep(.14f,.18f,X)) *
                FMath::SmoothStep(.85f,.885f,P.Z) * (1.f - FMath::SmoothStep(.99f,1.045f,P.Z)) * FMath::SmoothStep(.005f,.04f,P.Y);
            if (Mask <= 0.f) continue;
            const FVector2f UV = Grid(P);
            const int32 Col = FMath::FloorToInt(UV.X), Row = FMath::FloorToInt(UV.Y);
            Side.Points.Add({I, Col * Rows + Row, UV.X - Col, UV.Y - Row, Mask});
        }
        // Bind both sides of each soft layer to the same neutral material coordinates.
        const auto MapVertices = [&](const anatomy_cut::Mesh& Mesh, TArray<FPoint>& Points)
        {
            for (int32 I = 0; I < int32(Mesh.vertices.size()); ++I)
            {
                const FVector3f P = AnatomyToPosePoint(Mesh.vertices[I].position);
                const float X = Sign * P.X;
                if (P.Z < .86f || P.Z > 1.04f || X <= .04f || X >= .18f || P.Y <= .005f) continue;
                const FVector2f UV = Grid(P);
                const int32 Col = FMath::FloorToInt(UV.X), Row = FMath::FloorToInt(UV.Y);
                const float Weight = FMath::SmoothStep(.04f,.075f,X) * (1.f-FMath::SmoothStep(.15f,.18f,X)) *
                    FMath::SmoothStep(.005f,.04f,P.Y);
                Points.Add({I, Col * Rows + Row, UV.X-Col, UV.Y-Row, Weight});
            }
        };
        for (int32 I = 0; I < Parts.Num(); ++I)
        {
            if (Rig.Parts[I].Tissue == EAnatomyTissue::Rigid) continue;
            FSide::FPartMap Map{I, {}, {}};
            MapVertices(Parts[I].Exterior.mesh, Map.Surface);
            if (Parts[I].Volume) MapVertices(Parts[I].Volume->mesh, Map.Volume);
            if (!Map.Surface.IsEmpty() || !Map.Volume.IsEmpty()) Side.CreaseMaps.Add(MoveTemp(Map));
        }
    }
    ContactParts.Reset();
    const auto BindContact = [](const anatomy_cut::Mesh& Mesh, TArray<FContactPoint>& Out)
    {
        for (int32 I = 0; I < static_cast<int32>(Mesh.vertices.size()); ++I)
        {
            const FVector3f P = AnatomyToPosePoint(Mesh.vertices[I].position);
            if (P.Z > .40f && P.Z < 1.30f && FMath::Abs(P.X) < .27f) Out.Add({I, P});
        }
    };
    for (int32 I = 0; I < Parts.Num(); ++I)
    {
        if (Rig.Parts[I].Tissue == EAnatomyTissue::Rigid) continue;
        FContactPart Map{I, {}, {}};
        BindContact(Parts[I].Exterior.mesh, Map.Surface);
        if (Parts[I].Volume) BindContact(Parts[I].Volume->mesh, Map.Volume);
        if (!Map.Surface.IsEmpty() || !Map.Volume.IsEmpty()) ContactParts.Add(MoveTemp(Map));
    }
}

bool FAnatomyHipFold::ResolveContact(const FAnatomyRig& Rig, const anatomy_cut::Mesh& Skin,
    const FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const
{
    if (Pelvis == INDEX_NONE) return false;
    const auto& Surface = Frame.Parts[Rig.SkinPart].Surface;
    bool bContact = false;
    for (const auto& Side : Sides)
    {
        if (Side.Femur == INDEX_NONE) continue;
        const auto& Rest = Rig.Bones[Side.Femur];
        const auto Axis = (Rest.Tail - Rest.Head).GetSafeNormal();
        const auto Leg = Frame.Bones[Pelvis].Rotation.UnrotateVector(Frame.Bones[Side.Femur].Rotation.RotateVector(Axis));
        const float Gate = FMath::SmoothStep(.38f, .64f, Leg.Y - Axis.Y);
        if (Gate <= 0.f) continue;
        FAnatomyThighPatch Wall, Thigh;
        for (const auto& T : Side.WallFaces) Wall.Add(T, Surface.Positions);
        for (const auto& T : Side.FrontThighFaces) Thigh.Add(T, Surface.Positions);
        const auto Accumulate = [&](const TArray<int32>& Vertices, const FAnatomyThighPatch& Opposite, float Share) {
            for (const int32 I : Vertices)
            {
                const FVector3f Normal = Surface.SurfaceRotations[I].RotateVector(AnatomyToPosePoint(Skin.vertices[I].normal));
                const auto Offset = (Gate * Share) * Opposite.CompressionOffset(Surface.Positions[I], Normal);
                Corrections[I] += Offset;
                bContact |= !Offset.IsNearlyZero(1.e-6f);
            }
        };
        // Preserve the abdomen's support and share more of the displacement with
        // the compliant surface of the thigh immediately above the contact.
        Accumulate(Side.WallVertices, Thigh, .27f);
        Accumulate(Side.FrontThighVertices, Wall, .77f);
    }
    return bContact;
}

void FAnatomyHipFold::SupportAbdomen(const FAnatomyRig& Rig, const anatomy_cut::Mesh& Skin, FAnatomyPoseFrame& Frame) const
{
    if (Pelvis == INDEX_NONE) return;
    const auto& Carrier = Frame.Bones[Pelvis];
    const auto& RestHip = Rig.Bones[Pelvis].Head;
    const auto& Vertices = Frame.Parts[Rig.SkinPart].Surface.Positions;
    const auto& Weights = Rig.Parts[Rig.SkinPart].Surface;
    const FVector3f Forward = Carrier.Rotation.RotateVector(FVector3f::YAxisVector);
    struct FAnchor { FVector3f Center; float Travel, Gate; };
    struct FWallPoint { int32 Side, Column, Row; FVector3f Reference; };
    TArray<FAnchor, TInlineAllocator<72>> Anchors;
    TArray<FWallPoint> WallPoints;
    float PoseGate[2]{};
    const auto TorsoReference = [&](int32 I, FVector3f Rest)
    {
        FVector3f Ref = FVector3f::ZeroVector;
        const auto& W = Weights[I];
        for (int32 K = 0; K < 4 && W.Weights[K] > 0.f; ++K)
        {
            int32 J = W.Bones[K];
            if (J == Sides[0].Femur || J == Sides[1].Femur) J = Pelvis;
            Ref += W.Weights[K] * (Frame.Bones[J].Head + Frame.Bones[J].Rotation.RotateVector(Rest - Rig.Bones[J].Head));
        }
        return Ref;
    };
    FBox3f FieldBounds(ForceInit);
    // Read the whole abdominal wall before changing either side. For the reference
    // position keep spine motion, transferring only the leg's share to the pelvis.
    for (const auto& Side : Sides)
    {
        if (Side.Femur == INDEX_NONE) continue;
        const auto& Femur = Rig.Bones[Side.Femur];
        const FVector3f Axis = (Femur.Tail - Femur.Head).GetSafeNormal();
        const FVector3f Raised = Carrier.Rotation.UnrotateVector(Frame.Bones[Side.Femur].Rotation.RotateVector(Axis));
        const float Angle = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Axis.Dot(Raised), -1.f, 1.f)));
        const float Gate = FMath::SmoothStep(60.f, 83.f, Angle) * FMath::SmoothStep(.22f, .75f, Raised.Y - Axis.Y) *
            (1.f - FMath::SmoothStep(.40f, .78f, FMath::Abs(Raised.X - Axis.X)));
        if (Gate <= 0.f) continue;
        PoseGate[&Side - Sides] = Gate;
        for (int32 X = 1; X < Columns - 1; ++X)
            for (int32 Z = 20; Z < Rows; ++Z)
            {
                const auto& S = Side.Samples[X * Rows + Z];
                if (S.Triangle.X == INDEX_NONE) continue;
                FVector3f Posed = FVector3f::ZeroVector, Torso = FVector3f::ZeroVector;
                for (int32 Corner = 0; Corner < 3; ++Corner)
                {
                    const int32 I = S.Triangle[Corner];
                    const FVector3f Rest = AnatomyToPosePoint(Skin.vertices[I].position);
                    Posed += S.Barycentric[Corner] * Vertices[I];
                    Torso += S.Barycentric[Corner] * TorsoReference(I, Rest);
                }
                WallPoints.Add({int32(&Side - Sides), X, Z, Torso});
                if (X % 2 || (Z - 20) % 3) continue;
                const float Depth = FMath::Max(0.f, S.Rest.Y - RestHip.Y);
                const float Retreat = (Torso - Posed).Dot(Forward);
                const float AboveFold = FMath::SmoothStep(.013f, .055f, S.Rest.Z - RestHip.Z);
                const float Excess = 1.16f * AboveFold * FMath::Max(0.f, Retreat - .018f * Depth);
                const float Travel = FMath::Clamp(Excess, 0.f, FMath::Max(0.f, FMath::Min(Retreat, .34f * Depth)));
                const FVector3f Center = Carrier.Rotation.UnrotateVector(Posed - Carrier.Head);
                Anchors.Add({Center, Travel, Gate});
                FieldBounds += Center;
            }
    }
    if (Anchors.IsEmpty()) return;
    // Include the whole opposed thigh surface in deep flexion. A short forward
    // falloff can move the abdominal sheet through the neighbouring thigh triangles.
    const FVector3f Radius(.080f, .170f, .100f);
    const FVector3f InvRadius(1.f/Radius.X, 1.f/Radius.Y, 1.f/Radius.Z);
    FieldBounds = FBox3f(FieldBounds.Min - Radius, FieldBounds.Max + Radius);
    // The two sheets in a deep fold can occupy the same position. A shared
    // displacement there maintains contact while restoring the wall's support.
    ParallelFor(ContactParts.Num(), [&](int32 PartIndex)
    {
        const auto& Map = ContactParts[PartIndex];
        auto& Part = Frame.Parts[Map.Part];
        const auto Apply = [&](const TArray<FContactPoint>& Indices, FAnatomyPosedVertices& Mesh, bool bSurface)
        {
            if (Mesh.Positions.IsEmpty()) return;
            for (const auto& Point : Indices)
            {
                auto& P = Mesh.Positions[Point.Index];
                const FVector3f Local = Carrier.Rotation.UnrotateVector(P - Carrier.Head);
                if (!FieldBounds.IsInsideOrOn(Local)) continue;
                float Sum = 0.f, Offset = 0.f, NearestWallSquared = TNumericLimits<float>::Max();
                const float Wall = FMath::SmoothStep(RestHip.Z - .060f, RestHip.Z + .018f, Point.Rest.Z);
                for (const auto& A : Anchors)
                {
                    const float U = 1.f - ((Local - A.Center) * InvRadius).SizeSquared();
                    if (U <= 0.f) continue;
                    const float W = A.Gate * U * U * U;
                    Sum += W;
                    // Carry the thigh along only inside the opposed fold. The broad
                    // abdominal support kernel also covers free shaft in high poses.
                    NearestWallSquared = FMath::Min(NearestWallSquared, (Local - A.Center).SizeSquared());
                    Offset += W * A.Gate * A.Travel;
                }
                if (Offset <= 0.f) continue;
                const float Edge = FMath::Max(0.f, 1.f - Sum / 1.6f);
                const float NearWall = 1.f - FMath::SmoothStep(.045f, .085f, FMath::Sqrt(NearestWallSquared));
                P += (Offset / (Sum + .8f * Edge * Edge) * FMath::Lerp(NearWall, 1.f, Wall)) * Forward;
                if (bSurface) Part.Bounds += FVector(P.X, -P.Y, P.Z);
            }
        };
        Apply(Map.Surface, Part.Surface, true);
        Apply(Map.Volume, Part.Volume, false);
    });

    // Check the gap after the common contact displacement. Only move the free
    // abdominal sheet toward its own torso reference, within the measured gap.
    // Sample in neutral material coordinates so the raised leg never receives
    // this second displacement just because it enters the same spatial cell.
    FAnatomyThighPatch Patches[2];
    float FreeTravel[2][Columns][Rows]{};
    bool Used[2]{};
    const auto FreeReturn = [&](int32 D, FVector3f P, FVector3f Reference, float RestZ)
    {
        const float Retreat = (Reference - P).Dot(Forward) - .0005f;
        if (Retreat <= 0.f) return 0.f;
        float Gap = Patches[D].Clearance(P);
        const float Freedom = FMath::SmoothStep(.003f, .012f, Gap);
        if (Freedom <= 0.f) return 0.f;
        // Advance by the clearance from the current point. A nearly tangential
        // return can use more travel than the distance to the starting surface.
        float Travel = 0.f;
        for (int32 Step = 0; Step < 4; ++Step)
        {
            Travel += FMath::Min(Retreat - Travel, FMath::Max(0.f, Gap - AbdominalReturnClearance));
            if (Travel >= Retreat - .0001f || Gap <= AbdominalReturnClearance + .0001f) break;
            Gap = Patches[D].Clearance(P + Travel * Forward);
        }
        return PoseGate[D] * Freedom * FMath::SmoothStep(.015f, .048f, RestZ - RestHip.Z) * Travel;
    };
    for (const auto& Anchor : WallPoints)
    {
        const int32 D = Anchor.Side;
        if (!Used[D])
        {
            Used[D] = true;
            for (const auto& T : Sides[D].ThighFaces)
                Patches[D].Add(T, Vertices);
        }
        const auto& S = Sides[D].Samples[Anchor.Column * Rows + Anchor.Row];
        const auto& T = S.Triangle;
        const auto P = S.Barycentric.X * Vertices[T.X] + S.Barycentric.Y * Vertices[T.Y] + S.Barycentric.Z * Vertices[T.Z];
        FreeTravel[D][Anchor.Column][Anchor.Row] = FreeReturn(D, P, Anchor.Reference, S.Rest.Z);
    }
    ParallelFor(ContactParts.Num(), [&](int32 PartIndex)
    {
        const auto& Map = ContactParts[PartIndex];
        auto& Part = Frame.Parts[Map.Part];
        const auto ApplyFree = [&](const TArray<FContactPoint>& Points, FAnatomyPosedVertices& Mesh, bool bSurface)
        {
            if (Mesh.Positions.IsEmpty()) return;
            for (const auto& Point : Points)
            {
                const auto& R = Point.Rest;
                const int32 D = R.X < 0.f ? 0 : 1;
                const float X = (FMath::Abs(R.X) - XStart) / XStep;
                const float Z = (R.Z - ZStart) / ZStep;
                if (!Used[D] || X <= 0.f || X >= 12.f || Z <= 20.f || Z >= 46.f || R.Y <= -.015f) continue;
                const int32 L = FMath::FloorToInt(X), B = FMath::FloorToInt(Z);
                const float U = X - L, V = Z - B;
                const auto& Grid = FreeTravel[D];
                auto& P = Mesh.Positions[Point.Index];
                // At the edge of a folded sheet two wall points can project to
                // the same grid cell. Use the exterior vertex's own binding and
                // gap there. Interior layers use the continuous material field.
                const float Offset = bSurface && Map.Part == Rig.SkinPart ?
                    FreeReturn(D, P, TorsoReference(Point.Index, R), R.Z) :
                    FMath::BiLerp(Grid[L][B], Grid[L+1][B], Grid[L][B+1], Grid[L+1][B+1], U, V);
                const float Edge = FMath::SmoothStep(0.f, 2.f, X) * (1.f - FMath::SmoothStep(10.f, 12.f, X)) *
                    FMath::SmoothStep(20.f, 23.f, Z) * (1.f - FMath::SmoothStep(44.f, 46.f, Z));
                P += (Offset * Edge * FMath::SmoothStep(-.015f, .045f, R.Y)) * Forward;
                if (bSurface) Part.Bounds += FVector(P.X, -P.Y, P.Z);
            }
        };
        ApplyFree(Map.Surface, Part.Surface, true);
        ApplyFree(Map.Volume, Part.Volume, false);
    });
}

void FAnatomyHipFold::ApplyCrease(const FAnatomyRig& Rig, FAnatomyPoseFrame& Frame) const
{
    if (Pelvis == INDEX_NONE) return;
    const auto& Rotation = Frame.Bones[Pelvis].Rotation;
    const auto& Skin = Frame.Parts[Rig.SkinPart].Surface.Positions;
    for (const auto& Side : Sides)
    {
        if (Side.CreaseMaps.IsEmpty()) continue;
        const auto& Bone = Rig.Bones[Side.Femur];
        const FVector3f Axis = (Bone.Tail-Bone.Head).GetSafeNormal();
        const FVector3f Raised = Rotation.UnrotateVector(Frame.Bones[Side.Femur].Rotation.RotateVector(Axis));
        const float Angle = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Axis.Dot(Raised), -1.f, 1.f)));
        const float Gate = FMath::SmoothStep(62.f,80.f,Angle) * (1.f-FMath::SmoothStep(91.f,105.f,Angle)) *
            FMath::SmoothStep(.22f,.75f,Raised.Y-Axis.Y) * (1.f-FMath::SmoothStep(.40f,.78f,FMath::Abs(Raised.X-Axis.X)));
        if (Gate <= 0.f) continue;
        const float Length = FVector3f::Distance(Bone.Tail,Bone.Head);
        const int32 Low = FMath::Clamp(FMath::RoundToInt((Bone.Head.Z-.075f*Length-ZStart)/ZStep),1,Rows-4);
        const int32 High = FMath::Clamp(FMath::RoundToInt((Bone.Head.Z+.116f*Length-ZStart)/ZStep),Low+2,Rows-2);
        TArray<FVector3f> Field;
        Field.SetNumZeroed(Columns*Rows);
        for (int32 Col=0; Col<Columns; ++Col)
        {
            FVector2f Path[Rows];
            bool bComplete = true;
            for (int32 Z=Low-1; Z<=High+1; ++Z)
            {
                const auto& S = Side.Samples[Col*Rows+Z];
                const auto& T = S.Triangle;
                if (T.X == INDEX_NONE) { bComplete=false; break; }
                const FVector3f P = Rotation.UnrotateVector(S.Barycentric.X*Skin[T.X] + S.Barycentric.Y*Skin[T.Y] + S.Barycentric.Z*Skin[T.Z]);
                Path[Z] = FVector2f(P.Y,P.Z);
            }
            if (!bComplete) continue;
            const FVector2f U = (Path[Low+1]-Path[Low-1]).GetSafeNormal();
            const FVector2f V = (Path[High+1]-Path[High-1]).GetSafeNormal();
            const float C = FVector2f::DotProduct(U,V);
            const float Turn = 1.f-FMath::SmoothStep(.85f,.94f,FMath::Abs(C));
            if (Turn <= 0.f) continue;
            const FVector2f AB = Path[High]-Path[Low];
            const float A = FVector2f::DotProduct(AB,U), B = FVector2f::DotProduct(AB,V);
            const float Ta = (A-C*B)/(1.f-C*C), Tb = (B-C*A)/(1.f-C*C);
            const float Flanks = FMath::SmoothStep(.002f,.007f,FMath::Min(Ta,Tb)) *
                (1.f-FMath::SmoothStep(.14f,.16f,FMath::Max(Ta,Tb)));
            if (Flanks <= 0.f) continue;
            float Arc[Rows];
            Arc[Low]=0.f;
            for (int32 Z=Low+1; Z<=High; ++Z) Arc[Z]=Arc[Z-1]+(Path[Z]-Path[Z-1]).Size();
            if (Arc[High] <= UE_SMALL_NUMBER) continue;
            const FVector2f Tip = Path[Low]+Ta*U;
            const float Radius = FMath::Min(.5f*ZStep,.35f*FMath::Min(Ta,Tb));
            for (int32 Z=Low+1; Z<High; ++Z)
            {
                const float D = Arc[Z]/Arc[High]*(Ta+Tb)-Ta;
                FVector2f Target;
                if (D <= -Radius) Target = Tip+D*U;
                else if (D >= Radius) Target = Tip+D*V;
                else
                {
                    const float T=.5f+.5f*D/Radius;
                    Target=FMath::Lerp(FMath::Lerp(Tip-Radius*U,Tip,T),FMath::Lerp(Tip,Tip+Radius*V,T),T);
                }
                const FVector2f Offset = Target-Path[Z];
                Field[Col*Rows+Z] = Rotation.RotateVector(FVector3f(0.f,Offset.X,Offset.Y).GetClampedToMaxSize(.010f)) *
                    (.85f*Gate*Turn*Flanks);
            }
        }
        for (const auto& Map : Side.CreaseMaps)
        {
            auto& Part = Frame.Parts[Map.Part];
            const auto Apply = [&](const TArray<FPoint>& Points, TArray<FVector3f>& Positions, bool bSurface)
            {
                if (Positions.IsEmpty()) return;
                for (const auto& P : Points)
                {
                    const int32 I=P.Cell;
                    const FVector3f Delta = FMath::Lerp(FMath::Lerp(Field[I],Field[I+1],P.V),
                        FMath::Lerp(Field[I+Rows],Field[I+Rows+1],P.V),P.U);
                    auto& Point = Positions[P.Vertex];
                    Point += P.Mask*Delta;
                    if (bSurface) Part.Bounds += FVector(Point.X,-Point.Y,Point.Z);
                }
            };
            Apply(Map.Surface,Part.Surface.Positions,true);
            Apply(Map.Volume,Part.Volume.Positions,false);
        }
    }
}

void FAnatomyHipFold::Evaluate(const FAnatomyRig& Rig, const FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const
{
    if (Pelvis == INDEX_NONE) return;
    const auto& Rotation = Frame.Bones[Pelvis].Rotation;
    const auto& Vertices = Frame.Parts[Rig.SkinPart].Surface.Positions;
    for (const auto& Side : Sides)
    {
        if (Side.Points.IsEmpty()) continue;
        const auto& Bone = Rig.Bones[Side.Femur];
        const FVector3f Axis = (Bone.Tail - Bone.Head).GetSafeNormal();
        const FVector3f End = Rotation.UnrotateVector(Frame.Bones[Side.Femur].Rotation.RotateVector(Axis));
        const float Angle = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(FVector3f::DotProduct(Axis, End), -1.f, 1.f)));
        const float Gate = FMath::SmoothStep(.32f, .72f, End.Y - Axis.Y) * (1.f - FMath::SmoothStep(64.5f, 70.f, Angle));
        if (Gate <= 0.f) continue;
        constexpr int32 Count = Columns * Rows;
        TArray<FVector3f> Posed, Field;
        Posed.SetNumZeroed(Count);
        Field.SetNumZeroed(Count);
        for (int32 I = 0; I < Count; ++I)
        {
            const auto& S = Side.Samples[I];
            const auto& T = S.Triangle;
            if (T.X != INDEX_NONE) Posed[I] = S.Barycentric.X * Vertices[T.X] + S.Barycentric.Y * Vertices[T.Y] + S.Barycentric.Z * Vertices[T.Z];
        }
        // Redistribute a compressed fold towards the chord between its two flanks.
        // Subtract the original curvature so rigidly moving material keeps its relief.
        constexpr int32 Span = 4;
        for (int32 X = 0; X < Columns; ++X)
            for (int32 Z = Span; Z < Rows - Span; ++Z)
            {
                const int32 I = X * Rows + Z, A = I - Span, B = I + Span;
                const auto& S = Side.Samples;
                if (S[I].Triangle.X == INDEX_NONE || S[A].Triangle.X == INDEX_NONE || S[B].Triangle.X == INDEX_NONE) continue;
                const float RestLength = FVector3f::Distance(S[A].Rest, S[B].Rest);
                if (RestLength <= .055f || RestLength >= .088f) continue;
                const float Ratio = FVector3f::Distance(Posed[A], Posed[B]) / RestLength;
                const float Compression = (1.f - FMath::SmoothStep(.46f,.92f,Ratio)) * FMath::SmoothStep(.055f,.063f,RestLength) *
                    (1.f - FMath::SmoothStep(.078f,.088f,RestLength));
                const FVector3f Relief = S[I].Rest - .5f * (S[A].Rest + S[B].Rest);
                Field[I] = Compression * (.5f * (Posed[A] + Posed[B]) - Posed[I] + Rotation.RotateVector(Relief));
            }
        const auto Filter = [&Field](int32 I) { return .25f * (Field[I - 1] + 2.f * Field[I] + Field[I + 1]); };
        for (const auto& P : Side.Points)
        {
            const int32 I = P.Cell;
            const FVector3f Near = FMath::Lerp(Filter(I), Filter(I + 1), P.V);
            const FVector3f Far = FMath::Lerp(Filter(I + Rows), Filter(I + Rows + 1), P.V);
            Corrections[P.Vertex] += (.56f * Gate * P.Mask) * FMath::Lerp(Near, Far, P.U).GetClampedToMaxSize(.014f);
        }
    }
}

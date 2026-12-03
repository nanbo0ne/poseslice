#include "AnatomySkinSupport.h"

#include "AnatomyPoseRig.h"
#include "AnatomyRuntime.h"
#include "AnatomySkinEnvelope.h"
#include "Async/ParallelFor.h"

namespace
{
struct FNearest
{
    FVector Point = FVector::ZeroVector;
    uint32 Face = 0;
    double DistanceSquared;
    bool bFound = false;
};

FBox3d BoxFor(const anatomy_cut::detail::Bounds& Box)
{
    return FBox3d(FVector(Box.lo.x, -Box.hi.y, Box.lo.z), FVector(Box.hi.x, -Box.lo.y, Box.hi.z));
}

void FindNearest(const anatomy_cut::PreparedMesh& Mesh, FVector Position, FNearest& Hit,
    FVector Outward = FVector::ZeroVector)
{
    if (Mesh.tree.empty()) return;
    const auto Visit = [&](auto&& VisitNode, uint32 Index, double BoxDistance) -> void {
        if (BoxDistance >= Hit.DistanceSquared) return;
        const auto& Node = Mesh.tree[Index];
        if (Node.left != anatomy_cut::detail::missing)
        {
            const double Left = BoxFor(Mesh.tree[Node.left].bounds).ComputeSquaredDistanceToPoint(Position);
            const double Right = BoxFor(Mesh.tree[Node.right].bounds).ComputeSquaredDistanceToPoint(Position);
            if (Left <= Right)
            {
                VisitNode(VisitNode, Node.left, Left);
                VisitNode(VisitNode, Node.right, Right);
            }
            else
            {
                VisitNode(VisitNode, Node.right, Right);
                VisitNode(VisitNode, Node.left, Left);
            }
            return;
        }
        for (uint32 Offset = Node.begin; Offset < Node.end; ++Offset)
        {
            const uint32 Face = Mesh.order[Offset];
            const auto& Triangle = Mesh.mesh.triangles[Face].indices;
            const auto& Vertices = Mesh.mesh.vertices;
            const FVector A = ToUnrealVector(Vertices[Triangle[0]].position);
            const FVector B = ToUnrealVector(Vertices[Triangle[1]].position);
            const FVector C = ToUnrealVector(Vertices[Triangle[2]].position);
            const FVector Point = FMath::ClosestPointOnTriangleToPoint(Position, A, B, C);
            const FVector Delta = Position - Point;
            const double DistanceSquared = Delta.SizeSquared();
            if (DistanceSquared >= Hit.DistanceSquared || (!Outward.IsNearlyZero() &&
                FVector::DotProduct(Delta, Outward) < .33 * FMath::Sqrt(DistanceSquared))) continue;
            Hit = {Point, Face, DistanceSquared, true};
        }
    };
    Visit(Visit, 0, BoxFor(Mesh.tree[0].bounds).ComputeSquaredDistanceToPoint(Position));
}

void UpdateBounds(FAnatomyPosedPart& Part)
{
    Part.Bounds = FBox3d(ForceInit);
    for (const auto& Point : Part.Surface.Positions) Part.Bounds += FVector(Point.X, -Point.Y, Point.Z);
}
}

void FAnatomySkinSupport::Build(const FAnatomyRig& Rig, const TArray<FCutPartData>& Parts)
{
    SkinPart = Parts.IndexOfByPredicate([](const FCutPartData& Part) { return Part.Kind == TEXT("skin"); });
    FatPart = Parts.IndexOfByPredicate([](const FCutPartData& Part) { return Part.Layer == TEXT("approx_fat"); });
    if (SkinPart == INDEX_NONE) return;
    const auto& Skin = Parts[SkinPart].Exterior;
    HipFold.Build(Parts, Rig);
    TArray<int32> Bones;
    for (int32 Index = 0; Index < Parts.Num(); ++Index)
        if (Parts[Index].Layer == TEXT("bone")) Bones.Add(Index);

    const auto& Normals = Rig.SkinNormals;
    RestWelds.SetNum(Normals.WeldCount());
    SkinNeighbors.Reset();
    SkinNeighbors.SetNum(Normals.WeldCount());
    for (int32 Index = 0; Index < static_cast<int32>(Skin.mesh.vertices.size()); ++Index)
        RestWelds[Normals.WeldAt(Index)] = AnatomyToPosePoint(Skin.mesh.vertices[Index].position);
    for (const auto& Triangle : Skin.mesh.triangles)
    {
        for (int32 Corner = 0; Corner < 3; ++Corner)
        {
            const int32 A = Normals.WeldAt(Triangle.indices[Corner]);
            const int32 B = Normals.WeldAt(Triangle.indices[(Corner + 1) % 3]);
            if (A != B)
            {
                SkinNeighbors[A].AddUnique(B);
                SkinNeighbors[B].AddUnique(A);
            }
        }
    }

    const anatomy_coverage::SkinEnvelope Neutral(Skin);
    TArray<TArray<FBoneProbe>> ProbesByPart;
    ProbesByPart.SetNum(Bones.Num());
    ParallelFor(Bones.Num(), [&](int32 Index) {
        const int32 Part = Bones[Index];
        const auto& Mesh = Parts[Part].Exterior.mesh;
        const auto& Weights = Rig.Parts[Part].Surface;
        TMap<int32, TSet<FIntVector>> Cells;
        auto AddProbe = [&](anatomy_cut::Vec3 Point, int32 Bone) {
            if (!Rig.Bones.IsValidIndex(Bone)) return;
            const FVector3f RestPoint = AnatomyToPosePoint(Point);
            const FIntVector Cell(FMath::RoundToInt(RestPoint.X * 540.f),
                FMath::RoundToInt(RestPoint.Y * 540.f), FMath::RoundToInt(RestPoint.Z * 540.f));
            bool bAlreadySampled = false;
            Cells.FindOrAdd(Bone).Add(Cell, &bAlreadySampled);
            if (bAlreadySampled) return;
            const auto Hit = Neutral.Nearest(Point, .074);
            if (Hit.face == anatomy_cut::detail::missing) return;
            const float Travel = FVector3f::Distance(RestPoint, Rig.Bones[Bone].Head);
            const float Thickness = static_cast<float>(FMath::Sqrt(Hit.distance_squared));
            if (Thickness > .0018f && Neutral.Outside(Point)) return;
            const FString& Id = Rig.Bones[Bone].Id;
            const bool bNearElbow = Id.StartsWith(TEXT("forearm")) ||
                (Id.StartsWith(TEXT("upperarm")) && Travel > .13f);
            ProbesByPart[Index].Add({RestPoint, AnatomyToPosePoint(Hit.point), Bone,
                FMath::Clamp(Thickness + Travel * .4f, .033f, .12f), !bNearElbow});
        };
        for (int32 Vertex = 0; Vertex < Weights.Num(); ++Vertex)
            AddProbe(Mesh.vertices[Vertex].position, Weights[Vertex].Bones[0]);
        for (const auto& Triangle : Mesh.triangles)
        {
            const auto& T = Triangle.indices;
            const int32 Bone = Weights[T[0]].Bones[0];
            if (Bone != Weights[T[1]].Bones[0] || Bone != Weights[T[2]].Bones[0]) continue;
            const auto A = Mesh.vertices[T[0]].position;
            const auto B = Mesh.vertices[T[1]].position;
            const auto C = Mesh.vertices[T[2]].position;
            AddProbe(anatomy_cut::detail::Mul(anatomy_cut::detail::Add(A, anatomy_cut::detail::Add(B, C)), 1. / 3.), Bone);
        }
    }, EParallelForFlags::Unbalanced);
    BoneProbes.Reset();
    for (auto& Probes : ProbesByPart) BoneProbes.Append(MoveTemp(Probes));

    SoftCoverage.Reset();
    for (int32 Index = 0; Index < Parts.Num(); ++Index)
    {
        const FString& Layer = Parts[Index].Layer;
        if (Layer == TEXT("muscle") || Layer == TEXT("nerves") || Layer == TEXT("arteries") ||
            Layer == TEXT("veins") || Layer == TEXT("lymph") || Layer == TEXT("approx_fat") ||
            Layer == TEXT("breast_fat") || Layer == TEXT("breast_gland") ||
            Layer == TEXT("respiratory") || Layer == TEXT("urinary") || Layer == TEXT("reproductive"))
        {
            SoftCoverage.AddDefaulted_GetRef().Part = Index;
        }
    }
    const auto CollectCovered = [&Neutral](const anatomy_cut::Mesh& Mesh, TArray<FSoftProbe>& Probes, double Depth) {
        for (int32 Index = 0; Index < static_cast<int32>(Mesh.vertices.size()); ++Index)
        {
            const auto Point = Mesh.vertices[Index].position;
            const auto Hit = Neutral.Nearest(Point, Depth);
            if (Hit.face != anatomy_cut::detail::missing && !Neutral.Outside(Point))
                Probes.Add({AnatomyToPosePoint(Hit.point), Index});
        }
    };
    ParallelFor(SoftCoverage.Num(), [&](int32 Index) {
        auto& Cover = SoftCoverage[Index];
        const auto& Part = Parts[Cover.Part];
        const double Depth = Part.Layer == TEXT("muscle") ? .041 : .065;
        CollectCovered(Part.Exterior.mesh, Cover.Surface, Depth);
        if (Part.Volume) CollectCovered(Part.Volume->mesh, Cover.Volume, Depth);
    }, EParallelForFlags::Unbalanced);

    Anchors.SetNum(static_cast<int32>(Skin.mesh.vertices.size()));
    ParallelFor(Anchors.Num(), [&](int32 Index) {
        const auto& Vertex = Skin.mesh.vertices[Index];
        const FVector Position = ToUnrealVector(Vertex.position);
        const FVector3f WeldedNormal = Rig.SkinNormals.At(Index);
        const FVector Normal = WeldedNormal.IsNearlyZero() ? ToUnrealVector(Vertex.normal).GetSafeNormal() : FVector(WeldedNormal);
        constexpr double Maximum = .034;
        FNearest Hit{FVector::ZeroVector, 0, Maximum * Maximum};
        int32 PartIndex = INDEX_NONE;
        for (const int32 Bone : Bones)
        {
            const auto& Mesh = Parts[Bone].Exterior;
            FNearest Candidate = Hit;
            Candidate.bFound = false;
            FindNearest(Mesh, Position, Candidate, Normal);
            if (!Candidate.bFound) continue;
            Hit = Candidate;
            PartIndex = Bone;
        }
        if (PartIndex == INDEX_NONE || Hit.DistanceSquared < 1.e-10) return;
        const auto& Face = Parts[PartIndex].Exterior.mesh.triangles[Hit.Face].indices;
        const auto& Binding = Rig.Parts[PartIndex].Surface;
        const int32 Bone = Binding[Face[0]].Bones[0];
        if (Bone != Binding[Face[1]].Bones[0] || Bone != Binding[Face[2]].Bones[0]) return;
        const double Distance = FMath::Sqrt(Hit.DistanceSquared);
        Anchors[Index] = {FVector3f(Hit.Point), FVector3f((Position - Hit.Point) / Distance),
            float(FMath::Clamp(.42 * Distance, .0007, .0022)),
            float(1. - FMath::SmoothStep(.019, Maximum, Distance)), Bone};
    }, EParallelForFlags::Unbalanced);

    const auto PrepareTransfer = [&Skin](const anatomy_cut::Mesh& Mesh, TArray<FTransfer>& Out) {
        Out.SetNum(static_cast<int32>(Mesh.vertices.size()));
        ParallelFor(Out.Num(), [&](int32 Index) {
            const FVector Position = ToUnrealVector(Mesh.vertices[Index].position);
            FNearest Hit{FVector::ZeroVector, 0, FMath::Square(.085)};
            FindNearest(Skin, Position, Hit);
            if (!Hit.bFound) return;
            const auto& Triangle = Skin.mesh.triangles[Hit.Face].indices;
            const FVector A = ToUnrealVector(Skin.mesh.vertices[Triangle[0]].position);
            const FVector B = ToUnrealVector(Skin.mesh.vertices[Triangle[1]].position);
            const FVector C = ToUnrealVector(Skin.mesh.vertices[Triangle[2]].position);
            if (FVector::CrossProduct(B - A, C - A).SizeSquared() < 1.e-18) return;
            Out[Index] = {{int32(Triangle[0]), int32(Triangle[1]), int32(Triangle[2])},
                FVector3f(FMath::ComputeBaryCentric2D(Hit.Point, A, B, C))};
        }, EParallelForFlags::Unbalanced);
    };
    if (Parts[SkinPart].Volume) PrepareTransfer(Parts[SkinPart].Volume->mesh, SkinWall);
    if (FatPart != INDEX_NONE)
    {
        PrepareTransfer(Parts[FatPart].Exterior.mesh, FatSurface);
        if (Parts[FatPart].Volume) PrepareTransfer(Parts[FatPart].Volume->mesh, FatVolume);
    }
    const auto BindHip = [&Skin, &Neutral](const anatomy_cut::Mesh& Mesh, TArray<FHipTransfer>& Out) {
        for (int32 I = 0; I < static_cast<int32>(Mesh.vertices.size()); ++I)
        {
            const auto P = Mesh.vertices[I].position;
            if (P.z < .674 || P.z > 1.145 || std::abs(P.x) > .25 || P.y > .015) continue;
            const auto Hit = Neutral.Nearest(P, .069);
            if (Hit.face == anatomy_cut::detail::missing || Neutral.Outside(P)) continue;
            const auto& T = Skin.mesh.triangles[Hit.face].indices;
            FVector Barycentric;
            if (!FMath::ComputeBarycentricTri(ToUnrealVector(Hit.point), ToUnrealVector(Skin.mesh.vertices[T[0]].position),
                ToUnrealVector(Skin.mesh.vertices[T[1]].position), ToUnrealVector(Skin.mesh.vertices[T[2]].position),
                Barycentric, 1.e-20)) continue;
            const float Follow = 1.f - FMath::SmoothStep(.018f, .069f, float(FMath::Sqrt(Hit.distance_squared)));
            Out.Add({I, FIntVector(T[0], T[1], T[2]), Follow * FVector3f(Barycentric)});
        }
    };
    HipTransfers.Reset();
    for (int32 I = 0; I < Parts.Num(); ++I)
    {
        const auto Tissue = Rig.Parts[I].Tissue;
        if (I == SkinPart || Tissue == EAnatomyTissue::Fat || Tissue == EAnatomyTissue::Muscle || Tissue == EAnatomyTissue::Conduit)
            HipTransfers.Add({I, {}, {}});
    }
    ParallelFor(HipTransfers.Num(), [&](int32 Index) {
        auto& Map = HipTransfers[Index];
        const auto& Part = Parts[Map.Part];
        if (Map.Part != SkinPart) BindHip(Part.Exterior.mesh, Map.Surface);
        if (Part.Volume) BindHip(Part.Volume->mesh, Map.Volume);
    }, EParallelForFlags::Unbalanced);
}

void FAnatomySkinSupport::Apply(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh,
    FAnatomyPoseFrame& Frame, bool bApplyPressure) const
{
    if (!Frame.Parts.IsValidIndex(SkinPart)) return;
    auto& Skin = Frame.Parts[SkinPart];
    if (Skin.Surface.Positions.Num() != Anchors.Num() || Anchors.IsEmpty()) return;
    HipFold.ApplyCrease(Rig, Frame);
    HipFold.SupportAbdomen(Rig, SkinMesh.mesh, Frame);
    TArray<FVector3f> Corrections;
    Corrections.SetNumZeroed(Anchors.Num());
    if (bApplyPressure) HipFold.Evaluate(Rig, Frame, Corrections);
    TArray<FVector3f> HipContact;
    bool bHipContact = false;
    if (bApplyPressure)
    {
        HipContact.SetNumZeroed(Anchors.Num());
        bHipContact = HipFold.ResolveContact(Rig, SkinMesh.mesh, Frame, HipContact);
    }
    if (bHipContact)
    {
        TArray<FVector3f> WeldOffsets, Smoothed;
        WeldOffsets.SetNumZeroed(RestWelds.Num());
        for (int32 I = 0; I < HipContact.Num(); ++I)
        {
            auto& W = WeldOffsets[Rig.SkinNormals.WeldAt(I)];
            if (HipContact[I].SizeSquared() > W.SizeSquared()) W = HipContact[I];
        }
        Smoothed.SetNumUninitialized(WeldOffsets.Num());
        for (int32 Ring = 0; Ring < 2; ++Ring)
        {
            ParallelFor(WeldOffsets.Num(), [&](int32 I) {
                FVector3f Sum = WeldOffsets[I] * 2.f;
                float Total = 2.f;
                for (const int32 N : SkinNeighbors[I])
                {
                    const float W = 1.f - FMath::SmoothStep(.003f, .015f, FVector3f::Distance(RestWelds[I], RestWelds[N]));
                    Sum += W * WeldOffsets[N];
                    Total += W;
                }
                Smoothed[I] = Sum / Total;
            });
            Swap(WeldOffsets, Smoothed);
        }
        for (int32 I = 0; I < HipContact.Num(); ++I) HipContact[I] = WeldOffsets[Rig.SkinNormals.WeldAt(I)];
    }
    std::vector<anatomy_cut::Vec3> Surface;
    Surface.reserve(Skin.Surface.Positions.Num());
    for (int32 Index = 0; Index < Skin.Surface.Positions.Num(); ++Index)
    {
        auto& Point = Skin.Surface.Positions[Index];
        Point += Corrections[Index];
        if (bHipContact) Point += HipContact[Index];
        Surface.push_back({Point.X, -Point.Y, Point.Z});
    }
    const anatomy_coverage::SkinEnvelope Envelope(SkinMesh, &Surface);
    ParallelFor(Anchors.Num(), [&](int32 Index) {
        const auto& Anchor = Anchors[Index];
        if (Anchor.Bone == INDEX_NONE) return;
        const auto& Pose = Frame.Bones[Anchor.Bone];
        const auto& Reference = Rig.Bones[Anchor.Bone];
        const FVector3f Point = Pose.Head + Pose.Rotation.RotateVector(Anchor.RestPoint - Reference.Head);
        const FVector3f Direction = Pose.Rotation.RotateVector(Anchor.Direction);
        const float Gap = FVector3f::DotProduct(Skin.Surface.Positions[Index] - Point, Direction);
        // A bent skin patch can cross this anchor's local plane without exposing the bone.
        if (Gap >= Anchor.Minimum || !Envelope.Outside({Point.X, -Point.Y, Point.Z})) return;
        const FVector3f Offset = Direction * (FMath::Clamp(Anchor.Minimum - Gap, 0.f, .048f) * Anchor.Strength);
        Corrections[Index] += Offset;
        Skin.Surface.Positions[Index] += Offset;
    });
    ResolveBoneProbes(Rig, SkinMesh, Frame, Corrections);
    const auto Transfer = [&Corrections](const TArray<FTransfer>& Map, FAnatomyPosedVertices& Mesh) {
        if (Map.Num() != Mesh.Positions.Num()) return;
        ParallelFor(Map.Num(), [&](int32 Index) {
            const auto& V = Map[Index];
            Mesh.Positions[Index] += V.Barycentric.X * Corrections[V.Triangle[0]] +
                V.Barycentric.Y * Corrections[V.Triangle[1]] + V.Barycentric.Z * Corrections[V.Triangle[2]];
        });
    };
    Transfer(SkinWall, Skin.Volume);
    UpdateBounds(Skin);
    if (Frame.Parts.IsValidIndex(FatPart) && !Frame.Parts[FatPart].Surface.Positions.IsEmpty())
    {
        auto& Fat = Frame.Parts[FatPart];
        Transfer(FatSurface, Fat.Surface);
        Transfer(FatVolume, Fat.Volume);
        UpdateBounds(Fat);
    }
    if (bHipContact)
    {
        ParallelFor(HipTransfers.Num(), [&](int32 Index) {
            const auto& Map = HipTransfers[Index];
            auto& Part = Frame.Parts[Map.Part];
            const auto Move = [&](const TArray<FHipTransfer>& Mapping, FAnatomyPosedVertices& Mesh) {
                if (Mesh.Positions.IsEmpty()) return;
                for (const auto& V : Mapping)
                {
                    Mesh.Positions[V.Vertex] += V.Barycentric.X * HipContact[V.Triangle.X] +
                        V.Barycentric.Y * HipContact[V.Triangle.Y] + V.Barycentric.Z * HipContact[V.Triangle.Z];
                }
            };
            Move(Map.Surface, Part.Surface);
            Move(Map.Volume, Part.Volume);
            if (!Map.Surface.IsEmpty() && !Part.Surface.Positions.IsEmpty()) UpdateBounds(Part);
        }, EParallelForFlags::Unbalanced);
    }
    KeepSoftTissuesInside(Rig, SkinMesh, Frame);
}

void FAnatomySkinSupport::ResolveBoneProbes(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh,
    FAnatomyPoseFrame& Frame, TArray<FVector3f>& Corrections) const
{
    auto& Positions = Frame.Parts[SkinPart].Surface.Positions;
    const auto& Normals = Rig.SkinNormals;
    struct FContact
    {
        FVector3f Offset = FVector3f::ZeroVector;
        uint32 Face = anatomy_cut::detail::missing;
    };
    TArray<FContact> Contacts;
    Contacts.SetNum(BoneProbes.Num());
    constexpr int32 Iterations = 5;
    TArray<FVector3f> Field;
    TArray<FVector3f> Smoothed;
    std::vector<anatomy_cut::Vec3> Surface;
    Surface.resize(Positions.Num());
    for (int32 Iteration = 0; Iteration < Iterations; ++Iteration)
    {
        for (int32 Index = 0; Index < Positions.Num(); ++Index)
        {
            const auto& Point = Positions[Index];
            Surface[Index] = {Point.X, -Point.Y, Point.Z};
        }
        const anatomy_coverage::SkinEnvelope Envelope(SkinMesh, &Surface);
        ParallelFor(BoneProbes.Num(), [&](int32 Index) {
            Contacts[Index] = {};
            const auto& Probe = BoneProbes[Index];
            // Inside a folded elbow, the opposite arm surface may be just as close.
            if (!Probe.bAllowNeighboringFace && Iteration >= 3) return;
            const auto& Bone = Frame.Bones[Probe.Bone];
            const auto& Rest = Rig.Bones[Probe.Bone];
            const FVector3f Point = Bone.Head + Bone.Rotation.RotateVector(Probe.RestPoint - Rest.Head);
            const anatomy_cut::Vec3 Atlas{Point.X, -Point.Y, Point.Z};
            if (!Envelope.Outside(Atlas)) return;
            const auto IsFacingBone = [&](uint32 Face, anatomy_cut::Vec3 Closest) {
                const auto& T = SkinMesh.mesh.triangles[Face].indices;
                const FVector3f RestCenter = (RestWelds[Normals.WeldAt(T[0])] + RestWelds[Normals.WeldAt(T[1])] +
                    RestWelds[Normals.WeldAt(T[2])]) / 3.f;
                if (FVector3f::DistSquared(RestCenter, Probe.RestSkinPoint) > FMath::Square(Probe.MaxTravel)) return false;
                const FVector3f Delta = Point - AnatomyToPosePoint(Closest);
                const FVector3f Normal = FVector3f::CrossProduct(Positions[T[2]] - Positions[T[0]],
                    Positions[T[1]] - Positions[T[0]]).GetSafeNormal(1.e-17f);
                return !Normal.IsNearlyZero() && FVector3f::DotProduct(Delta, Normal) >= -0.0002f;
            };
            // At a tight bend the closest overall face may belong to the other leg or the torso.
            auto Hit = Envelope.Nearest(Atlas, .035);
            if (Hit.face == anatomy_cut::detail::missing || !IsFacingBone(Hit.face, Hit.point))
            {
                if (!Probe.bAllowNeighboringFace) return;
                Hit = Envelope.NearestWhen(Atlas, .045, IsFacingBone);
            }
            if (Hit.face == anatomy_cut::detail::missing) return;
            const auto& T = SkinMesh.mesh.triangles[Hit.face].indices;
            const FVector3f Delta = Point - AnatomyToPosePoint(Hit.point);
            const FVector3f Normal = FVector3f::CrossProduct(Positions[T[2]] - Positions[T[0]],
                Positions[T[1]] - Positions[T[0]]).GetSafeNormal(1.e-17f);
            const FVector3f Direction = Delta.SizeSquared() > 1.e-9f ? Delta.GetSafeNormal() : Normal;
            Contacts[Index] = {Direction * FMath::Min(.028f, Delta.Size() * 1.20f + .0013f), Hit.face};
        }, EParallelForFlags::Unbalanced);

        Field.Init(FVector3f::ZeroVector, RestWelds.Num());
        bool bAnyContact = false;
        for (const auto& Contact : Contacts)
        {
            if (Contact.Face == anatomy_cut::detail::missing) continue;
            bAnyContact = true;
            for (const auto Vertex : SkinMesh.mesh.triangles[Contact.Face].indices)
            {
                auto& Offset = Field[Normals.WeldAt(Vertex)];
                if (Offset.SizeSquared() < Contact.Offset.SizeSquared()) Offset = Contact.Offset;
            }
        }
        if (!bAnyContact) break;

        // Extend the displacement through connected skin, including UV seams, without crossing gaps between limbs.
        Smoothed.SetNum(Field.Num());
        for (int32 Ring = 0; Ring < 3; ++Ring)
        {
            ParallelFor(Field.Num(), [&](int32 Index) {
                auto Offset = Field[Index];
                for (const int32 Neighbor : SkinNeighbors[Index])
                {
                    const float EdgeLength = FVector3f::Distance(RestWelds[Index], RestWelds[Neighbor]);
                    const float Weight = 1.f - FMath::SmoothStep(.0015f, .023f, EdgeLength);
                    const auto Nearby = Field[Neighbor] * (.75f * Weight);
                    if (Nearby.SizeSquared() > Offset.SizeSquared()) Offset = Nearby;
                }
                Smoothed[Index] = Offset;
            });
            Swap(Field, Smoothed);
        }
        ParallelFor(Positions.Num(), [&](int32 Index) {
            const auto Offset = Field[Normals.WeldAt(Index)];
            Positions[Index] += Offset;
            Corrections[Index] += Offset;
        });
    }
}

void FAnatomySkinSupport::KeepSoftTissuesInside(const FAnatomyRig& Rig, const anatomy_cut::PreparedMesh& SkinMesh,
    FAnatomyPoseFrame& Frame) const
{
    // Preserve tissue that was beneath the skin at rest when contact compresses it.
    // Existing openings and rigid tissues never enter this pass.
    const auto& Skin = Frame.Parts[SkinPart].Surface.Positions;
    std::vector<anatomy_cut::Vec3> Surface;
    Surface.reserve(Skin.Num());
    for (const auto& Point : Skin) Surface.push_back({Point.X, -Point.Y, Point.Z});
    const anatomy_coverage::SkinEnvelope Envelope(SkinMesh, &Surface);
    const auto& Normals = Rig.SkinNormals;
    const auto Constrain = [&](const TArray<FSoftProbe>& Probes, FAnatomyPosedVertices& Mesh) {
        if (Mesh.Positions.IsEmpty()) return false;
        bool bChanged = false;
        for (const auto& Probe : Probes)
        {
            auto& Point = Mesh.Positions[Probe.Vertex];
            const anatomy_cut::Vec3 Atlas{Point.X, -Point.Y, Point.Z};
            if (!Envelope.Outside(Atlas)) continue;
            const auto IsNearBinding = [&](uint32 Face, anatomy_cut::Vec3 Closest) {
                const auto& T = SkinMesh.mesh.triangles[Face].indices;
                const FVector3f Center = (RestWelds[Normals.WeldAt(T[0])] + RestWelds[Normals.WeldAt(T[1])] +
                    RestWelds[Normals.WeldAt(T[2])]) / 3.f;
                if (FVector3f::DistSquared(Center, Probe.RestSkinPoint) > FMath::Square(.082f)) return false;
                const FVector3f Normal = FVector3f::CrossProduct(Skin[T[2]] - Skin[T[0]], Skin[T[1]] - Skin[T[0]]);
                return FVector3f::DotProduct(Point - AnatomyToPosePoint(Closest), Normal) > 0.f;
            };
            const auto Hit = Envelope.NearestWhen(Atlas, .040, IsNearBinding);
            if (Hit.face == anatomy_cut::detail::missing) continue;
            const auto& T = SkinMesh.mesh.triangles[Hit.face].indices;
            const auto Normal = FVector3f::CrossProduct(Skin[T[2]] - Skin[T[0]], Skin[T[1]] - Skin[T[0]]).GetSafeNormal(1.e-17f);
            const FVector3f Boundary = AnatomyToPosePoint(Hit.point);
            FVector3f Target = Boundary - .003f * Normal;
            if (Envelope.Outside({Target.X, -Target.Y, Target.Z}))
            {
                // Project back along the approach before giving up on a sharp crease or edge.
                Target = Boundary - .0018f * (Point - Boundary).GetSafeNormal(1.e-16f);
                if (Envelope.Outside({Target.X, -Target.Y, Target.Z})) continue;
            }
            Point = Target;
            bChanged = true;
        }
        return bChanged;
    };
    ParallelFor(SoftCoverage.Num(), [&](int32 Index) {
        const auto& Cover = SoftCoverage[Index];
        auto& Part = Frame.Parts[Cover.Part];
        if (Constrain(Cover.Surface, Part.Surface)) UpdateBounds(Part);
        Constrain(Cover.Volume, Part.Volume);
    }, EParallelForFlags::Unbalanced);
}

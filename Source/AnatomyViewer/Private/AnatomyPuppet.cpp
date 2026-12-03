#include "AnatomyPuppet.h"

#include "Misc/FileHelper.h"
#include "ProceduralMeshComponent.h"

namespace
{
bool OwnsSegment(const FString& Id)
{
    if (Id == TEXT("pelvis") || Id == TEXT("spine") || Id == TEXT("chest") ||
        Id == TEXT("neck") || Id == TEXT("head") || Id == TEXT("jaw")) return true;
    if (Id.Contains(TEXT("_twist"))) return false;
    for (const TCHAR* Stem : {TEXT("upperarm_"), TEXT("forearm_"), TEXT("hand_"), TEXT("thigh_"),
        TEXT("calf_"), TEXT("foot_"), TEXT("toe_"), TEXT("thumb_"), TEXT("index_"), TEXT("middle_"),
        TEXT("ring_"), TEXT("pinky_")})
        if (Id.StartsWith(Stem)) return true;
    return false;
}

FVector3f TransformPoint(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Bones, int32 Bone, FVector3f Rest)
{
    return Bones[Bone].Head + Bones[Bone].Rotation.RotateVector(Rest - Rig.Bones[Bone].Head);
}

struct FRimSample { const anatomy_cut::Vertex* Vertex; int32 Material; };

anatomy_cut::Mesh FitJointCover(const FAnatomyRigBone& Bone, const TArray<FRimSample>& Rim)
{
    anatomy_cut::Mesh Cover;
    const bool bHinge = !Bone.Hinge.IsNearlyZero();
    const FVector3f Z = bHinge ? Bone.Hinge.GetSafeNormal() : (Bone.Tail - Bone.Head).GetSafeNormal();
    if (Rim.Num() < 12 || Z.IsNearlyZero()) return Cover;
    const FVector3f Hint = FMath::Abs(Z.Z) < .8f ? FVector3f::ZAxisVector : FVector3f::XAxisVector;
    const FVector3f X = Hint.Cross(Z).GetSafeNormal(), Y = Z.Cross(X);
    const FVector3f Axes[]{X, Y, Z};
    TArray<float> Distances[3];
    for (const auto& Sample : Rim)
    {
        const auto Delta = AnatomyToPosePoint(Sample.Vertex->position) - Bone.Head;
        for (int32 I = 0; I < 3; ++I) Distances[I].Add(FMath::Abs(Delta.Dot(Axes[I])));
    }
    float Radii[3]{};
    for (int32 I = 0; I < 3; ++I)
    {
        Distances[I].Sort();
        Radii[I] = Distances[I][Distances[I].Num() * 7 / 10] * .89f;
    }
    // The cover sits within the joined rim, with a shorter longitudinal axis.
    Radii[2] = FMath::Clamp(Radii[2], .32f * FMath::Min(Radii[0], Radii[1]),
        (bHinge ? .84f : .67f) * FMath::Max(Radii[0], Radii[1]));
    if (FMath::Min3(Radii[0], Radii[1], Radii[2]) < .003f) return Cover;
    constexpr int32 Rings = 12, Steps = 24;
    for (int32 R = 0; R <= Rings; ++R)
    {
        const float Latitude = UE_PI * float(R) / Rings;
        for (int32 S = 0; S <= Steps; ++S)
        {
            const float Longitude = 2.f * UE_PI * float(S) / Steps;
            const FVector3f Unit(FMath::Sin(Latitude) * FMath::Cos(Longitude),
                FMath::Sin(Latitude) * FMath::Sin(Longitude), FMath::Cos(Latitude));
            const FVector3f Point = Bone.Head + Unit.X * Radii[0] * X + Unit.Y * Radii[1] * Y + Unit.Z * Radii[2] * Z;
            const FVector3f Normal = (Unit.X / Radii[0] * X + Unit.Y / Radii[1] * Y + Unit.Z / Radii[2] * Z).GetSafeNormal();
            const FRimSample* Sample = &Rim[0];
            float Best = TNumericLimits<float>::Max();
            for (const auto& Candidate : Rim)
            {
                const float Distance = FVector3f::DistSquared(Point, AnatomyToPosePoint(Candidate.Vertex->position));
                if (Distance < Best) { Best = Distance; Sample = &Candidate; }
            }
            auto Vertex = *Sample->Vertex;
            Vertex.position = {Point.X, -Point.Y, Point.Z};
            Vertex.normal = {Normal.X, -Normal.Y, Normal.Z};
            Cover.vertices.push_back(Vertex);
            if (R > 0 && S > 0)
            {
                const uint32 D = uint32(R * (Steps + 1) + S), C = D - 1, B = D - Steps - 1, A = B - 1;
                if (R > 1) Cover.triangles.push_back({{A, B, C}, Sample->Material});
                if (R < Rings) Cover.triangles.push_back({{B, D, C}, Sample->Material});
            }
        }
    }
    return Cover;
}
}

bool FAnatomyPuppet::Build(USceneComponent& Parent, const anatomy_cut::Mesh& Skin, const FAnatomyRig& Rig,
    const TArray<UMaterialInstanceDynamic*>& Materials)
{
    if (IsBuilt()) return true;
    if (!Rig.Parts.IsValidIndex(Rig.SkinPart)) return false;
    const auto& Bindings = Rig.Parts[Rig.SkinPart].Surface;
    const int32 Pelvis = Rig.Find(TEXT("pelvis"));
    if (Bindings.Num() != static_cast<int32>(Skin.vertices.size()) || Pelvis == INDEX_NONE) return false;

    TArray<int32> Owners;
    for (int32 I = 0; I < Rig.Bones.Num(); ++I)
    {
        const auto& Bone = Rig.Bones[I];
        Owners.Add(OwnsSegment(Bone.Id) ? I : Bone.Parent == INDEX_NONE ? Pelvis : Owners[Bone.Parent]);
    }
    TArray<anatomy_cut::Mesh> Segments;
    Segments.SetNum(Rig.Bones.Num());
    TArray<TMap<uint32, uint32>> SegmentVertices;
    SegmentVertices.SetNum(Segments.Num());

    // Weld edge keys at UV seams while retaining each triangle's original texture coordinates.
    TMap<FIntVector, uint32> Welds;
    TArray<uint32> WeldAt;
    for (const auto& Vertex : Skin.vertices)
    {
        const auto P = Vertex.position;
        const FIntVector Key(FMath::RoundToInt(P.x * 1.e6), FMath::RoundToInt(P.y * 1.e6), FMath::RoundToInt(P.z * 1.e6));
        const uint32* Found = Welds.Find(Key);
        const uint32 Weld = Found ? *Found : Welds.Num();
        if (!Found) Welds.Add(Key, Weld);
        WeldAt.Add(Weld);
    }
    const auto EdgeKey = [&](uint32 A, uint32 B) {
        const uint32 WA = WeldAt[A], WB = WeldAt[B];
        return (uint64(FMath::Min(WA, WB)) << 32) | FMath::Max(WA, WB);
    };
    const int32 Spine = Rig.Find(TEXT("spine")), Chest = Rig.Find(TEXT("chest"));
    const int32 Neck = Rig.Find(TEXT("neck")), Head = Rig.Find(TEXT("head")), Shoulder = Rig.Find(TEXT("upperarm_l"));
    const bool bTorso = Spine != INDEX_NONE && Chest != INDEX_NONE && Neck != INDEX_NONE &&
        Head != INDEX_NONE && Shoulder != INDEX_NONE;
    TArray<int32> FaceBones;
    for (const auto& Face : Skin.triangles)
    {
        const auto& V = Face.indices;
        TMap<int32, float, TInlineSetAllocator<16>> Shares;
        for (uint32 Vertex : V)
        {
            const auto& Binding = Bindings[Vertex];
            for (int32 I = 0; I < 4 && Binding.Weights[I] > 0.f; ++I)
                Shares.FindOrAdd(Owners[Binding.Bones[I]]) += Binding.Weights[I];
        }
        int32 Bone = Pelvis;
        float Largest = 0.f;
        for (const auto& Entry : Shares)
            if (Entry.Value > Largest || (Entry.Value == Largest && Entry.Key < Bone))
            {
                Largest = Entry.Value;
                Bone = Entry.Key;
            }
        // Keep the front and back of the torso in continuous sections even where
        // the anatomy bindings deliberately pull the armpit towards the arm.
        if (bTorso)
        {
            const FVector3f Center = (AnatomyToPosePoint(Skin.vertices[V[0]].position) +
                AnatomyToPosePoint(Skin.vertices[V[1]].position) + AnatomyToPosePoint(Skin.vertices[V[2]].position)) / 3.f;
            const float TorsoWidth = FMath::Abs(Rig.Bones[Shoulder].Head.X) + .031f;
            const float ShoulderHeight = Rig.Bones[Neck].Head.Z;
            if (FMath::Abs(Center.X) < TorsoWidth && Center.Z > Rig.Bones[Pelvis].Head.Z + .055f &&
                Center.Z < Rig.Bones[Head].Head.Z - .014f)
            {
                const float ChestBase = Rig.Bones[Chest].Head.Z - .058f - FMath::Clamp(.30f * Center.Y, 0.f, .041f);
                if (Center.Z < Rig.Bones[Spine].Head.Z - .012f) Bone = Pelvis;
                else if (Center.Z < ChestBase) Bone = Spine;
                else if (Center.Z < ShoulderHeight + .010f || FMath::Abs(Center.X) > .073f) Bone = Chest;
                else if (Bone != Head && Rig.Bones[Bone].Id != TEXT("jaw")) Bone = Neck;
            }
        }
        FaceBones.Add(Bone);
    }
    TArray<FIntVector> Neighbors;
    Neighbors.Init(FIntVector(INDEX_NONE), FaceBones.Num());
    TMap<uint64, FIntPoint> OpenEdges;
    for (int32 Index = 0; Index < FaceBones.Num(); ++Index)
    {
        const auto& V = Skin.triangles[Index].indices;
        for (int32 I = 0; I < 3; ++I)
        {
            if (WeldAt[V[I]] == WeldAt[V[(I + 1) % 3]]) continue;
            const uint64 Key = EdgeKey(V[I], V[(I + 1) % 3]);
            FIntPoint Other;
            if (OpenEdges.RemoveAndCopyValue(Key, Other))
            {
                Neighbors[Index][I] = Other.X;
                Neighbors[Other.X][Other.Y] = Index;
            }
            else OpenEdges.Add(Key, FIntPoint(Index, I));
        }
    }
    OpenEdges.Empty();
    const auto BeforeSmoothing = FaceBones;
    for (int32 Index = 0; Index < FaceBones.Num(); ++Index)
    {
        const auto& N = Neighbors[Index];
        if (N.X == INDEX_NONE || N.Y == INDEX_NONE || N.Z == INDEX_NONE) continue;
        const int32 A = BeforeSmoothing[N.X], B = BeforeSmoothing[N.Y], C = BeforeSmoothing[N.Z];
        if (A == B && B == C) FaceBones[Index] = A;
    }

    TMap<uint64, int32> Edges;
    TMap<int32, TArray<FRimSample>> CoverRims;
    struct FSeamSide { uint32 Start; int32 Bands, Material; bool bReverse; };
    TMap<uint32, TArray<FSeamSide, TInlineAllocator<4>>> Seams;
    anatomy_cut::Mesh Joins;
    for (int32 Index = 0; Index < FaceBones.Num(); ++Index)
    {
        const auto& Face = Skin.triangles[Index];
        const auto& V = Face.indices;
        const int32 Bone = FaceBones[Index];
        auto& Segment = Segments[Bone];
        auto Copy = Face;
        for (auto& Vertex : Copy.indices)
        {
            auto& Remap = SegmentVertices[Bone];
            if (const uint32* Existing = Remap.Find(Vertex)) Vertex = *Existing;
            else
            {
                const uint32 New = static_cast<uint32>(Segment.vertices.size());
                Segment.vertices.push_back(Skin.vertices[Vertex]);
                Remap.Add(Vertex, New);
                Vertex = New;
            }
        }
        Segment.triangles.push_back(Copy);

        for (int32 I = 0; I < 3; ++I)
        {
            const uint32 A = V[I], B = V[(I + 1) % 3], WA = WeldAt[A], WB = WeldAt[B];
            if (WA == WB) continue;
            const uint64 Key = EdgeKey(A, B);
            int32 Other;
            if (!Edges.RemoveAndCopyValue(Key, Other))
            {
                Edges.Add(Key, Bone);
                continue;
            }
            if (Other == Bone) continue;

            // The cover lies along the arc of the adjoining cross section.
            // Its outside radii come directly from the resting skin at this seam.
            int32 Pivot = FMath::Max(Bone, Other);
            if (Rig.Bones[Bone].Parent != INDEX_NONE && Owners[Rig.Bones[Bone].Parent] == Other) Pivot = Bone;
            if (Rig.Bones[Other].Parent != INDEX_NONE && Owners[Rig.Bones[Other].Parent] == Bone) Pivot = Other;
            const bool bHinge = !Rig.Bones[Pivot].Hinge.IsNearlyZero();
            const FString& Id = Rig.Bones[Pivot].Id;
            const bool bLargeJoint = Id.StartsWith(TEXT("thigh_")) || Id.StartsWith(TEXT("upperarm_"));
            const int32 Bands = bHinge || bLargeJoint ? 8 : 3;
            if ((bHinge || bLargeJoint) && (Id.StartsWith(TEXT("calf_")) || Id.StartsWith(TEXT("forearm_")) || bLargeJoint))
            {
                auto& Rim = CoverRims.FindOrAdd(Pivot);
                Rim.Add({&Skin.vertices[A], Face.material});
                Rim.Add({&Skin.vertices[B], Face.material});
            }
            const uint32 Start = static_cast<uint32>(Joins.vertices.size());
            Seams.FindOrAdd(WA).Add({Start, Bands, Face.material, true});
            Seams.FindOrAdd(WB).Add({Start + 1, Bands, Face.material, false});
            for (int32 Row = 0; Row <= Bands; ++Row)
            {
                const float Alpha = float(Row) / Bands;
                for (uint32 Corner : {A, B})
                {
                    const auto& Vertex = Skin.vertices[Corner];
                    Joins.vertices.push_back(Vertex);
                    JoinPoints.Add({Bone, Other, Pivot, Alpha, AnatomyToPosePoint(Vertex.position),
                        AnatomyToPosePoint(Vertex.normal)});
                }
                if (Row == 0) continue;
                const uint32 Previous = Start + uint32((Row - 1) * 2), Current = Previous + 2;
                Joins.triangles.push_back({{Previous + 1, Previous, Current}, Face.material});
                Joins.triangles.push_back({{Previous + 1, Current, Current + 1}, Face.material});
            }
        }
    }

    // Two segments meet along the same arc on either side of a rim vertex.
    // At a three-way junction the separate arcs bound an additional patch.
    for (const auto& Entry : Seams)
    {
        const auto& Sides = Entry.Value;
        if (Sides.Num() < 3) continue;
        const uint32 Center = static_cast<uint32>(Joins.vertices.size());
        Joins.vertices.push_back(Joins.vertices[Sides[0].Start]);
        auto& Junction = JoinJunctions.AddDefaulted_GetRef();
        for (const auto& Side : Sides)
        {
            for (int32 Band = 0; Band < Side.Bands; ++Band)
            {
                const uint32 A = Side.Start + uint32(Band * 2), B = A + 2;
                Junction.Rim.Add(A);
                Joins.triangles.push_back({{Side.bReverse ? B : A, Side.bReverse ? A : B, Center}, Side.Material});
            }
        }
    }

    for (int32 Bone = 0; Bone < Segments.Num(); ++Bone)
    {
        if (Segments[Bone].triangles.empty()) continue;
        auto* Component = AddAnatomyMesh(Parent);
        UploadAnatomyMesh(*Component, Segments[Bone], Materials);
        Component->SetVisibility(false);
        Pieces.Add({Bone, Component});
    }
    if (!Joins.triangles.empty())
    {
        JoinMesh = AddAnatomyMesh(Parent);
        UploadAnatomyMesh(*JoinMesh, Joins, Materials, &JoinTopology);
        JoinMesh->SetVisibility(false);
    }
    for (const auto& [Joint, Rim] : CoverRims)
    {
        const auto& Bone = Rig.Bones[Joint];
        auto Cover = FitJointCover(Bone, Rim);
        if (Cover.triangles.empty() || Bone.Parent == INDEX_NONE) continue;
        auto* Component = AddAnatomyMesh(Parent);
        UploadAnatomyMesh(*Component, Cover, Materials);
        Component->SetVisibility(false);
        Covers.Add({Joint, Owners[Bone.Parent], Component});
    }
    return IsBuilt();
}

void FAnatomyPuppet::Present(const FAnatomyRig& Rig, const TArray<FAnatomyPosedBone>& Bones, bool bVisible)
{
    if (!bVisible || Bones.Num() != Rig.Bones.Num())
    {
        Hide();
        return;
    }
    for (const auto& Piece : Pieces)
    {
        const auto& Bone = Bones[Piece.Bone];
        const FVector Translation = FVector(Bone.Head - Bone.Rotation.RotateVector(Rig.Bones[Piece.Bone].Head)) * 100.;
        Piece.Mesh->SetRelativeTransform(FTransform(FQuat(Bone.Rotation), Translation));
        Piece.Mesh->SetVisibility(true);
    }
    for (const auto& Cover : Covers)
    {
        const auto& Bone = Bones[Cover.Joint];
        const auto& Parent = Bones[Cover.Parent];
        const FQuat4f Rotation = FQuat4f::Slerp(Parent.Rotation, Bone.Rotation, .5f);
        const FVector3f Offset = Bone.Head - Rotation.RotateVector(Rig.Bones[Cover.Joint].Head);
        Cover.Mesh->SetRelativeTransform(FTransform(FQuat(Rotation), FVector(Offset) * 100.));
        Cover.Mesh->SetVisibility(FMath::Abs(Parent.Rotation | Bone.Rotation) < .998f);
    }
    if (!JoinMesh) return;

    FAnatomyPosedVertices Bridge;
    const int32 VertexCount = JoinPoints.Num() + JoinJunctions.Num();
    Bridge.Positions.Reserve(VertexCount);
    Bridge.Normals.Reserve(VertexCount);
    Bridge.SurfaceRotations.Reserve(VertexCount);
    for (const auto& Point : JoinPoints)
    {
        const FVector3f Pivot = Rig.Bones[Point.Pivot].Head;
        const FVector3f Center = FMath::Lerp(TransformPoint(Rig, Bones, Point.From, Pivot),
            TransformPoint(Rig, Bones, Point.To, Pivot), Point.Alpha);
        const FQuat4f Rotation = FQuat4f::Slerp(Bones[Point.From].Rotation, Bones[Point.To].Rotation, Point.Alpha);
        Bridge.Positions.Add(Center + Rotation.RotateVector(Point.Rest - Pivot));
        Bridge.Normals.Add(Rotation.RotateVector(Point.Normal));
        Bridge.SurfaceRotations.Add(Rotation);
    }
    for (const auto& Junction : JoinJunctions)
    {
        FVector3f Center = FVector3f::ZeroVector, Normal = FVector3f::ZeroVector;
        for (uint32 Index : Junction.Rim)
        {
            Center += Bridge.Positions[Index];
            Normal += Bridge.Normals[Index];
        }
        Bridge.Positions.Add(Center / Junction.Rim.Num());
        Bridge.Normals.Add(Normal.GetSafeNormal());
        Bridge.SurfaceRotations.Add(Bridge.SurfaceRotations[Junction.Rim[0]]);
    }
    JoinMesh->SetVisibility(UpdateAnatomyMeshPose(*JoinMesh, Bridge, JoinTopology));
}

void FAnatomyPuppet::Hide()
{
    for (const auto& Piece : Pieces) Piece.Mesh->SetVisibility(false);
    for (const auto& Cover : Covers) Cover.Mesh->SetVisibility(false);
    if (JoinMesh) JoinMesh->SetVisibility(false);
}

double FAnatomyPuppet::RigidTriangleError() const
{
    double Error = 0.;
    for (const auto& Piece : Pieces)
    {
        const FTransform Transform = Piece.Mesh->GetRelativeTransform();
        for (int32 Slot = 0; Slot < Piece.Mesh->GetNumSections(); ++Slot)
        {
            const auto* Section = Piece.Mesh->GetProcMeshSection(Slot);
            if (!Section) continue;
            const auto& Vertices = Section->ProcVertexBuffer;
            const auto& Indices = Section->ProcIndexBuffer;
            for (int32 I = 0; I + 2 < Indices.Num(); I += 87)
            {
                const FVector A = Vertices[Indices[I]].Position;
                const FVector B = Vertices[Indices[I+1]].Position - A;
                const FVector C = Vertices[Indices[I+2]].Position - A;
                const FVector B1 = Transform.TransformVector(B), C1 = Transform.TransformVector(C);
                const double Area = B.Cross(C).Size();
                if (Area > 1.e-7) Error = FMath::Max(Error, FMath::Abs(B1.Cross(C1).Size() / Area - 1.));
                for (const auto& Edge : {B, C, C - B})
                    if (Edge.SizeSquared() > 1.e-7)
                        Error = FMath::Max(Error, FMath::Abs(Transform.TransformVector(Edge).Size() / Edge.Size() - 1.));
            }
        }
    }
    return Error;
}

bool FAnatomyPuppet::SaveQaMesh(const FString& Path) const
{
    FString Obj;
    int32 Offset = 1;
    const auto Append = [&](const TCHAR* Group, UProceduralMeshComponent* Mesh) {
        if (!Mesh || !Mesh->IsVisible()) return;
        Obj += FString::Printf(TEXT("g %s_%d\n"), Group, Offset);
        const FTransform Transform = Mesh->GetRelativeTransform();
        for (int32 Slot = 0; Slot < Mesh->GetNumSections(); ++Slot)
        {
            const auto* Section = Mesh->GetProcMeshSection(Slot);
            if (!Section) continue;
            for (const auto& Vertex : Section->ProcVertexBuffer)
            {
                const FVector P = Transform.TransformPosition(Vertex.Position);
                Obj += FString::Printf(TEXT("v %.8f %.8f %.8f\n"), P.X, P.Y, P.Z);
            }
            const auto& Indices = Section->ProcIndexBuffer;
            for (int32 I = 0; I + 2 < Indices.Num(); I += 3)
                Obj += FString::Printf(TEXT("f %d %d %d\n"), Offset + Indices[I], Offset + Indices[I + 1], Offset + Indices[I + 2]);
            Offset += Section->ProcVertexBuffer.Num();
        }
    };
    for (const auto& Piece : Pieces) Append(TEXT("segment"), Piece.Mesh);
    for (const auto& Cover : Covers) Append(TEXT("cover"), Cover.Mesh);
    Append(TEXT("join"), JoinMesh);
    return !Obj.IsEmpty() && FFileHelper::SaveStringToFile(Obj, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

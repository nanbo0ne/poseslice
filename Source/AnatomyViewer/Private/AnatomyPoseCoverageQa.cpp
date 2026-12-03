#include "AnatomyPoseCoverageQa.h"

#include "AnatomyRuntime.h"
#include "AnatomySkinEnvelope.h"
#include "Async/ParallelFor.h"
#include "Dom/JsonObject.h"

namespace
{
using anatomy_coverage::SkinEnvelope;
using anatomy_cut::Mesh;
using anatomy_cut::Vec3;
using anatomy_cut::detail::Add;
using anatomy_cut::detail::Cross;
using anatomy_cut::detail::Dot;
using anatomy_cut::detail::Mul;
using anatomy_cut::detail::Sub;

constexpr double FinishTolerance = .001;
constexpr double ChangeTolerance = .0005;

Vec3 ToAtlas(FVector3f Position)
{
    return {Position.X, -Position.Y, Position.Z};
}

template <typename PositionAt>
Vec3 Center(const anatomy_cut::Triangle& Triangle, const PositionAt& Position)
{
    const auto& V = Triangle.indices;
    return Mul(Add(Position(V[0]), Add(Position(V[1]), Position(V[2]))), 1. / 3.);
}

// Teeth, eyes and hair may intentionally appear outside the skin. The alternate
// color-coded cerebrum is authored alongside the head, unlike the in-place cerebrum.
bool IsCoveredPart(const FAnatomyPart& Part)
{
    return Part.Kind != TEXT("skin") && Part.Layer != TEXT("eyes") && !Part.Layer.StartsWith(TEXT("hair_")) &&
        Part.Layer != TEXT("brain_alt") &&
        !Part.Id.StartsWith(TEXT("Female_Skeletal_Teeth_"));
}

bool IsFocusBone(const FAnatomyPart& Part)
{
    if (Part.Layer != TEXT("bone")) return false;
    for (const TCHAR* Suffix : {TEXT("_Calcaneus"), TEXT("_Tarsal"), TEXT("_Metatarsal"), TEXT("_Phalanges_Foot"),
        TEXT("_Malleolus"), TEXT("_Tibia"), TEXT("_Fibula"), TEXT("_Femur"), TEXT("_Pelvis"), TEXT("_Pubis"),
        TEXT("_Carpal"), TEXT("_Metacarpal"), TEXT("_Phalanges_Hand"), TEXT("_Radius"), TEXT("_Ulna")})
    {
        if (Part.Id.EndsWith(Suffix)) return true;
    }
    return false;
}

double Exposure(const SkinEnvelope& Skin, Vec3 Point)
{
    return Skin.Outside(Point) ? Skin.SurfaceDistance(Point) : 0.;
}

struct FExposure
{
    int32 Sampled = 0, Exposed = 0, RestExposed = 0, NewOrWidened = 0;
    double Max = 0., RestMax = 0., NewMax = 0.;
    Vec3 Worst{};

    void Accumulate(const FExposure& Other)
    {
        Sampled += Other.Sampled;
        Exposed += Other.Exposed;
        RestExposed += Other.RestExposed;
        NewOrWidened += Other.NewOrWidened;
        RestMax = FMath::Max(RestMax, Other.RestMax);
        NewMax = FMath::Max(NewMax, Other.NewMax);
        if (Other.Max <= Max) return;
        Max = Other.Max;
        Worst = Other.Worst;
    }

    TSharedRef<FJsonObject> ToJson() const
    {
        auto Record = MakeShared<FJsonObject>();
        Record->SetNumberField(TEXT("samples"), Sampled);
        Record->SetNumberField(TEXT("exposed_samples_over_1mm"), Exposed);
        Record->SetNumberField(TEXT("neutral_exposed_samples_over_1mm"), RestExposed);
        Record->SetNumberField(TEXT("new_or_wider_samples"), NewOrWidened);
        Record->SetNumberField(TEXT("max_exposure_mm"), 1000. * Max);
        Record->SetNumberField(TEXT("neutral_max_exposure_mm"), 1000. * RestMax);
        Record->SetNumberField(TEXT("max_new_or_wider_exposure_mm"), 1000. * NewMax);
        if (Max >= FinishTolerance)
            Record->SetArrayField(TEXT("worst_atlas_xyz_m"), {MakeShared<FJsonValueNumber>(Worst.x),
                MakeShared<FJsonValueNumber>(Worst.y), MakeShared<FJsonValueNumber>(Worst.z)});
        return Record;
    }
};

TSharedRef<FJsonObject> SurfaceStrain(const Mesh& Rest, const std::vector<Vec3>& Current)
{
    int32 HipTriangles = 0, HipCollapsed = 0, HipStretched = 0, WholeCollapsed = 0, WholeStretched = 0;
    double HipMinimum = 1., HipMaximum = 1.;
    for (const auto& Triangle : Rest.triangles)
    {
        const auto& V = Triangle.indices;
        const auto Source = [&](uint32 Index) { return Rest.vertices[Index].position; };
        const auto A = Source(V[0]), B = Source(V[1]), C = Source(V[2]);
        const auto RestNormal = Cross(Sub(B, A), Sub(C, A));
        const double RestAreaSquared = Dot(RestNormal, RestNormal);
        if (RestAreaSquared < 1.e-16) continue;
        const auto Normal = Cross(Sub(Current[V[1]], Current[V[0]]), Sub(Current[V[2]], Current[V[0]]));
        const double Ratio = std::sqrt(Dot(Normal, Normal) / RestAreaSquared);
        const bool bCollapsed = Ratio < .20, bStretched = Ratio > 3.;
        WholeCollapsed += bCollapsed;
        WholeStretched += bStretched;
        const auto Mid = Center(Triangle, Source);
        if (Mid.z < .80 || Mid.z > 1.10 || std::abs(Mid.x) > .245) continue;
        HipMinimum = FMath::Min(HipMinimum, Ratio);
        HipMaximum = FMath::Max(HipMaximum, Ratio);
        ++HipTriangles;
        HipCollapsed += bCollapsed;
        HipStretched += bStretched;
    }
    auto Record = MakeShared<FJsonObject>();
    Record->SetNumberField(TEXT("whole_body_triangles_below_20_percent_area"), WholeCollapsed);
    Record->SetNumberField(TEXT("whole_body_triangles_above_300_percent_area"), WholeStretched);
    Record->SetNumberField(TEXT("hip_band_triangles"), HipTriangles);
    Record->SetNumberField(TEXT("hip_band_triangles_below_20_percent_area"), HipCollapsed);
    Record->SetNumberField(TEXT("hip_band_triangles_above_300_percent_area"), HipStretched);
    Record->SetNumberField(TEXT("hip_min_area_ratio"), HipMinimum);
    Record->SetNumberField(TEXT("hip_max_area_ratio"), HipMaximum);
    return Record;
}
}

bool FAnatomyPoseCoverageAudit::Initialize(const FAnatomyData& Data, const TArray<FCutPartData>& Rest, int32 Skin)
{
    if (Data.Parts.Num() != Rest.Num() || !Rest.IsValidIndex(Skin)) return false;
    const SkinEnvelope Neutral(Rest[Skin].Exterior);
    if (Neutral.Empty()) return false;
    SkinPart = Skin;
    Parts.SetNum(Rest.Num());
    ParallelFor(TEXT("BuildAnatomyCoverageSamples"), Rest.Num(), 1, [&](int32 PartIndex) {
        const auto& Part = Data.Parts[PartIndex];
        if (!IsCoveredPart(Part)) return;
        const auto& Mesh = Rest[PartIndex].Exterior.mesh;
        const uint32 Budget = IsFocusBone(Part) ? 2400 : Part.Layer == TEXT("bone") ? 850 : 220;
        const auto Position = [&](uint32 Index) { return Mesh.vertices[Index].position; };
        const uint32 VertexCount = static_cast<uint32>(Mesh.vertices.size());
        const uint32 TriangleCount = static_cast<uint32>(Mesh.triangles.size());
        const uint32 VertexStride = FMath::Max(1u, FMath::DivideAndRoundUp(VertexCount, Budget));
        const uint32 TriangleStride = FMath::Max(1u, FMath::DivideAndRoundUp(TriangleCount, Budget));
        auto& Samples = Parts[PartIndex];
        Samples.Reserve(FMath::DivideAndRoundUp(VertexCount, VertexStride) + FMath::DivideAndRoundUp(TriangleCount, TriangleStride));
        for (uint32 Index = 0; Index < VertexCount; Index += VertexStride)
            Samples.Add({Index, float(Exposure(Neutral, Position(Index))), false});
        for (uint32 Index = 0; Index < TriangleCount; Index += TriangleStride)
            Samples.Add({Index, float(Exposure(Neutral, Center(Mesh.triangles[Index], Position))), true});
    });
    return true;
}

TSharedRef<FJsonObject> FAnatomyPoseCoverageAudit::Measure(const FAnatomyData& Data, const TArray<FCutPartData>& Rest,
    const FAnatomyPoseFrame& Frame) const
{
    auto Report = MakeShared<FJsonObject>();
    if (Frame.bPreview || !Frame.Parts.IsValidIndex(SkinPart) || Frame.Parts.Num() != Parts.Num())
    {
        Report->SetBoolField(TEXT("complete"), false);
        return Report;
    }
    const auto Start = FPlatformTime::Seconds();
    const auto& SkinPose = Frame.Parts[SkinPart].Surface.Positions;
    const auto& Skin = Rest[SkinPart].Exterior;
    if (SkinPose.Num() != static_cast<int32>(Skin.mesh.vertices.size()))
    {
        Report->SetBoolField(TEXT("complete"), false);
        return Report;
    }
    std::vector<Vec3> PosedSkin;
    PosedSkin.reserve(SkinPose.Num());
    for (const auto& Position : SkinPose) PosedSkin.push_back(ToAtlas(Position));
    const SkinEnvelope Posed(Skin, &PosedSkin);
    TArray<FExposure> Results;
    Results.SetNum(Rest.Num());
    ParallelFor(TEXT("MeasureAnatomyCoverage"), Rest.Num(), 1, [&](int32 Index) {
        const auto& Mesh = Rest[Index].Exterior.mesh;
        const auto& Positions = Frame.Parts[Index].Surface.Positions;
        if (Positions.Num() != static_cast<int32>(Mesh.vertices.size())) return;
        const auto Position = [&](uint32 Vertex) { return ToAtlas(Positions[Vertex]); };
        auto& Result = Results[Index];
        for (const auto& Sample : Parts[Index])
        {
            const Vec3 Point = Sample.bTriangle ? Center(Mesh.triangles[Sample.Index], Position) : Position(Sample.Index);
            const double Depth = Exposure(Posed, Point);
            ++Result.Sampled;
            Result.Exposed += Depth > FinishTolerance;
            Result.RestExposed += Sample.RestExposure > FinishTolerance;
            Result.RestMax = FMath::Max(Result.RestMax, double(Sample.RestExposure));
            if (Depth > Result.Max)
            {
                Result.Max = Depth;
                Result.Worst = Point;
            }
            if (Depth > FinishTolerance && Depth - Sample.RestExposure > ChangeTolerance)
            {
                ++Result.NewOrWidened;
                Result.NewMax = FMath::Max(Result.NewMax, Depth);
            }
        }
    });

    bool bComplete = !Posed.Empty();
    TMap<FString, FExposure> Layers;
    auto FocusBones = MakeShared<FJsonObject>();
    auto Findings = MakeShared<FJsonObject>();
    for (int32 Index = 0; Index < Results.Num(); ++Index)
    {
        const auto& Result = Results[Index];
        bComplete &= Result.Sampled == Parts[Index].Num();
        if (Result.Sampled == 0) continue;
        const auto& Part = Data.Parts[Index];
        Layers.FindOrAdd(Part.Layer).Accumulate(Result);
        const bool bFocus = IsFocusBone(Part);
        if (!bFocus && Result.Max < FinishTolerance && Result.RestMax < FinishTolerance) continue;
        auto Record = Result.ToJson();
        Record->SetStringField(TEXT("layer"), Part.Layer);
        if (bFocus) FocusBones->SetObjectField(Part.Id, Record);
        if (Result.Max >= FinishTolerance || Result.RestMax >= FinishTolerance)
            Findings->SetObjectField(Part.Id, Record);
    }
    auto LayerResults = MakeShared<FJsonObject>();
    for (const auto& [Layer, Result] : Layers) LayerResults->SetObjectField(Layer, Result.ToJson());
    Report->SetBoolField(TEXT("complete"), bComplete);
    Report->SetNumberField(TEXT("float_tolerance_mm"), 1000. * FinishTolerance);
    Report->SetNumberField(TEXT("change_tolerance_mm"), 1000. * ChangeTolerance);
    Report->SetObjectField(TEXT("layers"), LayerResults);
    Report->SetObjectField(TEXT("foot_hand_and_hip_bones"), FocusBones);
    Report->SetObjectField(TEXT("parts_with_exposure"), Findings);
    Report->SetObjectField(TEXT("skin_area_strain"), SurfaceStrain(Skin.mesh, PosedSkin));
    Report->SetNumberField(TEXT("elapsed_seconds"), FPlatformTime::Seconds() - Start);
    return Report;
}

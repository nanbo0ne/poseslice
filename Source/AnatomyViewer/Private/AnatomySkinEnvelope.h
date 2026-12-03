#pragma once

#include "AnatomyCutCore.h"

namespace anatomy_coverage
{
using namespace anatomy_cut::detail;
using anatomy_cut::Mesh;
using anatomy_cut::PreparedMesh;
using anatomy_cut::Vec3;

inline double BoxDistanceSquared(const Bounds& Box, Vec3 Point)
{
    const auto X = std::max({Box.lo.x - Point.x, Point.x - Box.hi.x, 0.});
    const auto Y = std::max({Box.lo.y - Point.y, Point.y - Box.hi.y, 0.});
    const auto Z = std::max({Box.lo.z - Point.z, Point.z - Box.hi.z, 0.});
    return X * X + Y * Y + Z * Z;
}

inline Vec3 ClosestOnTriangle(Vec3 P, Vec3 A, Vec3 B, Vec3 C)
{
    const auto AB = Sub(B, A), AC = Sub(C, A), AP = Sub(P, A);
    const double D1 = Dot(AB, AP), D2 = Dot(AC, AP);
    if (D1 <= 0. && D2 <= 0.) return A;
    const auto BP = Sub(P, B);
    const double D3 = Dot(AB, BP), D4 = Dot(AC, BP);
    if (D3 >= 0. && D4 <= D3) return B;
    const double VC = D1 * D4 - D3 * D2;
    if (VC <= 0. && D1 >= 0. && D3 <= 0.) return Add(A, Mul(AB, D1 / (D1 - D3)));
    const auto CP = Sub(P, C);
    const double D5 = Dot(AB, CP), D6 = Dot(AC, CP);
    if (D6 >= 0. && D5 <= D6) return C;
    const double VB = D5 * D2 - D1 * D6;
    if (VB <= 0. && D2 >= 0. && D6 <= 0.) return Add(A, Mul(AC, D2 / (D2 - D6)));
    const double VA = D3 * D6 - D5 * D4;
    if (VA <= 0. && D4 >= D3 && D5 >= D6)
        return Add(B, Mul(Sub(C, B), (D4 - D3) / ((D4 - D3) + (D5 - D6))));
    const double Sum = VA + VB + VC;
    return Sum > 1.e-30 ? Add(A, Add(Mul(AB, VB / Sum), Mul(AC, VC / Sum))) : A;
}

// Keeps the rest-mesh triangle index and order, rebuilding only the spatial bounds.
class SkinEnvelope
{
public:
    struct SurfaceHit
    {
        std::uint32_t face = missing;
        Vec3 point{};
        double distance_squared = std::numeric_limits<double>::infinity();
    };

    explicit SkinEnvelope(const PreparedMesh& Rest, const std::vector<Vec3>* Pose = nullptr)
        : Source(Rest), Position(Pose), Tree(Rest.tree)
    {
        if (!Position) return;
        if (Position->size() != Source.mesh.vertices.size())
        {
            Tree.clear();
            return;
        }
        for (std::size_t I = Tree.size(); I > 0; --I)
        {
            auto& Item = Tree[I - 1];
            Item.bounds = {};
            if (Item.left != missing)
            {
                for (const auto Child : {Item.left, Item.right})
                {
                    Item.bounds.AddPoint(Tree[Child].bounds.lo);
                    Item.bounds.AddPoint(Tree[Child].bounds.hi);
                }
            }
            else
            {
                for (auto Entry = Item.begin; Entry < Item.end; ++Entry)
                    for (const auto Vertex : Source.mesh.triangles[Source.order[Entry]].indices)
                        Item.bounds.AddPoint(At(Vertex));
            }
        }
    }

    bool Empty() const { return Tree.empty(); }

    // Conservative vote across oblique rays. Signed crossings treat folded,
    // overlapping sections as an enclosed region rather than cancelling by parity.
    bool Outside(Vec3 Point) const
    {
        if (Tree.empty()) return false;
        if (BoxDistanceSquared(Tree.front().bounds, Point) > 0.) return true;
        constexpr Vec3 Directions[]{{1., .19371, .30293}, {-.21913, 1., .41957}, {.31739, -.58273, 1.}};
        for (const auto Direction : Directions)
        {
            int Crossings = 0;
            if (!Trace(0, Point, Direction, Crossings) || Crossings != 0) return false;
        }
        return true;
    }

    SurfaceHit Nearest(Vec3 Point, double Maximum = std::numeric_limits<double>::infinity()) const
    {
        return NearestWhen(Point, Maximum, [](std::uint32_t, Vec3) { return true; });
    }

    template <typename FacePredicate>
    SurfaceHit NearestWhen(Vec3 Point, double Maximum, const FacePredicate& Accept) const
    {
        SurfaceHit Best;
        Best.distance_squared = Maximum * Maximum;
        if (!Tree.empty()) FindNearest(0, Point, Best, Accept);
        return Best;
    }

    double SurfaceDistance(Vec3 Point) const { return std::sqrt(Nearest(Point).distance_squared); }

private:
    const PreparedMesh& Source;
    const std::vector<Vec3>* Position;
    std::vector<Node> Tree;

    Vec3 At(std::uint32_t Index) const
    {
        return Position ? (*Position)[Index] : Source.mesh.vertices[Index].position;
    }

    static bool Intersects(Vec3 Point, Vec3 Ray, const Bounds& Box)
    {
        double First = 0., Last = std::numeric_limits<double>::infinity();
        for (int I = 0; I < 3; ++I)
        {
            // The three directions used by Outside have no zero components.
            double Near = (Axis(Box.lo, I) - Axis(Point, I)) / Axis(Ray, I);
            double Far = (Axis(Box.hi, I) - Axis(Point, I)) / Axis(Ray, I);
            if (Near > Far) std::swap(Near, Far);
            First = std::max(First, Near);
            Last = std::min(Last, Far);
            if (Last < First) return false;
        }
        return true;
    }

    bool Trace(std::uint32_t Index, Vec3 Point, Vec3 Ray, int& Crossings) const
    {
        const auto& Item = Tree[Index];
        if (!Intersects(Point, Ray, Item.bounds)) return true;
        if (Item.left != missing)
            return Trace(Item.left, Point, Ray, Crossings) && Trace(Item.right, Point, Ray, Crossings);
        constexpr double EdgeTolerance = 1.e-8;
        for (auto I = Item.begin; I < Item.end; ++I)
        {
            const auto& T = Source.mesh.triangles[Source.order[I]].indices;
            const auto A = At(T[0]), AB = Sub(At(T[1]), A), AC = Sub(At(T[2]), A);
            const auto H = Cross(Ray, AC);
            const double Det = Dot(AB, H);
            if (std::abs(Det) <= 1.e-12) continue;
            const auto Delta = Sub(Point, A);
            const double U = Dot(Delta, H) / Det;
            if (U < -EdgeTolerance || U > 1. + EdgeTolerance) continue;
            const auto Q = Cross(Delta, AB);
            const double V = Dot(Ray, Q) / Det;
            if (V < -EdgeTolerance || U + V > 1. + EdgeTolerance) continue;
            const double Distance = Dot(AC, Q) / Det;
            if (Distance <= 1.e-8) continue;
            // A grazing shared edge should not count as evidence of exposure.
            if (U <= EdgeTolerance || V <= EdgeTolerance || 1. - U - V <= EdgeTolerance) return false;
            Crossings += Det > 0. ? 1 : -1;
        }
        return true;
    }

    template <typename FacePredicate>
    void FindNearest(std::uint32_t Index, Vec3 Point, SurfaceHit& Best, const FacePredicate& Accept) const
    {
        const auto& Item = Tree[Index];
        if (BoxDistanceSquared(Item.bounds, Point) >= Best.distance_squared) return;
        if (Item.left != missing)
        {
            auto First = Item.left, Second = Item.right;
            if (BoxDistanceSquared(Tree[First].bounds, Point) > BoxDistanceSquared(Tree[Second].bounds, Point))
                std::swap(First, Second);
            FindNearest(First, Point, Best, Accept);
            FindNearest(Second, Point, Best, Accept);
            return;
        }
        for (auto I = Item.begin; I < Item.end; ++I)
        {
            const auto Face = Source.order[I];
            const auto& T = Source.mesh.triangles[Face].indices;
            const auto Closest = ClosestOnTriangle(Point, At(T[0]), At(T[1]), At(T[2]));
            const auto Offset = Sub(Point, Closest);
            const double Distance = Dot(Offset, Offset);
            if (Distance < Best.distance_squared && Accept(Face, Closest)) Best = {Face, Closest, Distance};
        }
    }
};
}

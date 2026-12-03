#pragma once
#include "AnatomyCutCore.h"
#include <map>
#include <queue>

namespace anatomy_disc
{
using namespace anatomy_cut;
using namespace anatomy_cut::detail;
constexpr unsigned Sides = 64;
struct Disc
{
    Plane plane;
    Vec3 center;
    double radius;
    Frame frame;
    std::array<Plane, Sides> walls;
    Disc(Plane p, Vec3 c, double r) : plane(p), center(c), radius(r), frame(p)
    {
        for (unsigned i = 0; i < Sides; ++i)
        {
            const double a = (i + .5) * 2. * 3.141592653589793 / Sides;
            const auto n = Add(Mul(frame.u, std::cos(a)), Mul(frame.v, std::sin(a)));
            walls[i] = {n, Dot(n, center) + radius * std::cos(3.141592653589793 / Sides)};
        }
    }
    double radial2(Vec3 point) const
    {
        const auto delta = Sub(point, center);
        const auto proj = Sub(delta, Mul(plane.normal, Dot(delta, plane.normal)));
        return Dot(proj, proj);
    }
};
inline Plane Reverse(Plane p) { return {Mul(p.normal, -1.), -p.offset}; }
using Polygon = std::vector<Vertex>;

inline void Partition(const Polygon& poly, Plane p, Polygon& inside, Polygon& outside)
{
    bool coplanar = true;
    for (size_t i = 0; i < poly.size(); ++i)
    {
        const auto& a = poly[i]; const auto& b = poly[(i + 1) % poly.size()];
        double da = Dot(a.position, p.normal) - p.offset, db = Dot(b.position, p.normal) - p.offset;
        if (std::abs(da) < 1.e-10) da = 0.;
        if (std::abs(db) < 1.e-10) db = 0.;
        coplanar &= da == 0.;
        if (da <= 0.) inside.push_back(a);
        if (da >= 0.) outside.push_back(a);
        if (da * db < 0.)
        {
            const auto v = Mix(a, b, da / (da - db));
            inside.push_back(v); outside.push_back(v);
        }
    }
    if (coplanar) outside.clear();
}
inline bool OutsideBounds(const Polygon& poly, const Disc& d)
{
    const Vec2 c = d.frame.Project(d.center);
    Vec2 lo{1.e30,1.e30}, hi{-1.e30,-1.e30};
    for (const auto& v : poly)
    {
        const auto p = d.frame.Project(v.position);
        lo.x = std::min(lo.x,p.x); lo.y = std::min(lo.y,p.y);
        hi.x = std::max(hi.x,p.x); hi.y = std::max(hi.y,p.y);
    }
    const auto delta = Sub(c, Vec2{std::clamp(c.x,lo.x,hi.x),std::clamp(c.y,lo.y,hi.y)});
    return Dot(delta,delta) > d.radius*d.radius;
}
template<class Outside>
Polygon WithinDisc(Polygon poly, const Disc& d, Outside outside)
{
    if (poly.size()<3) return {};
    if (OutsideBounds(poly,d)) { outside(std::move(poly)); return {}; }
    const double inner2 = d.radius*d.radius*.9975923633360985;
    if (std::all_of(poly.begin(),poly.end(),[&](auto& v){return d.radial2(v.position) <= inner2;})) return poly;
    for (auto wall : d.walls)
    {
        if (std::all_of(poly.begin(),poly.end(),[&](auto& v){return Dot(v.position,wall.normal)<=wall.offset;})) continue;
        Polygon kept, removed;
        Partition(poly,wall,kept,removed);
        if (removed.size()>=3) outside(std::move(removed));
        if (kept.size()<3) return {};
        poly = std::move(kept);
    }
    return poly;
}
inline void Emit(Mesh& mesh, const Polygon& poly, int material, Vec3 shift = {})
{
    if (poly.size()<3) return;
    const auto start = static_cast<uint32_t>(mesh.vertices.size());
    for (auto vertex : poly) { vertex.position = Add(vertex.position,shift); mesh.vertices.push_back(vertex); }
    for (uint32_t i=1; i+1<poly.size(); ++i)
    {
        const auto cross = Cross(Sub(poly[i].position,poly[0].position),Sub(poly[i+1].position,poly[0].position));
        if (Dot(cross,cross)>1.e-25) mesh.triangles.push_back({{start,start+i,start+i+1},material});
    }
}
inline double SegmentDistance2(Vec3 p,Vec3 a,Vec3 b)
{
    const auto e=Sub(b,a);
    const double t=std::clamp(Dot(Sub(p,a),e)/std::max(1.e-24,Dot(e,e)),0.,1.);
    const auto v=Sub(p,Add(a,Mul(e,t))); return Dot(v,v);
}
inline double FaceDistance2(Vec3 p,Vec3 a,Vec3 b,Vec3 c)
{
    auto ab=Sub(b,a), ac=Sub(c,a), n=Cross(ab,ac);
    const double nn=Dot(n,n);
    if(nn>1.e-24 && Dot(Cross(ab,Sub(p,a)),n)>=0. && Dot(Cross(Sub(c,b),Sub(p,b)),n)>=0. && Dot(Cross(Sub(a,c),Sub(p,c)),n)>=0.)
    {
        const double h=Dot(Sub(p,a),n); return h*h/nn;
    }
    return std::min({SegmentDistance2(p,a,b),SegmentDistance2(p,b,c),SegmentDistance2(p,c,a)});
}
struct Islands
{
    PreparedMesh mesh;
    std::vector<int> group;
    std::vector<double> area;
    int nearest(Vec3 p) const
    {
        if(area.size()==1) return 0;
        double best=1.e30; int result=-1;
        auto lower=[&](const Bounds& b){
            auto v=Sub(p,Vec3{std::clamp(p.x,b.lo.x,b.hi.x),std::clamp(p.y,b.lo.y,b.hi.y),std::clamp(p.z,b.lo.z,b.hi.z)});
            return Dot(v,v);
        };
        auto visit=[&](auto&& self,uint32_t id)->void{
            const auto& node=mesh.tree[id];
            if(lower(node.bounds)>=best) return;
            if(node.left!=missing)
            {
                auto a=node.left,b=node.right;
                if(lower(mesh.tree[b].bounds)<lower(mesh.tree[a].bounds)) std::swap(a,b);
                self(self,a); self(self,b); return;
            }
            for(auto i=node.begin;i<node.end;++i)
            {
                auto idTri=mesh.order[i];
                auto ids=mesh.mesh.triangles[idTri].indices;
                auto& v=mesh.mesh.vertices;
                double d=FaceDistance2(p,v[ids[0]].position,v[ids[1]].position,v[ids[2]].position);
                if(d<best){best=d;result=group[idTri];}
            }
        };
        if(!mesh.tree.empty()) visit(visit,0);
        return result;
    }
};
struct Union
{
    std::vector<int> parents;
    explicit Union(size_t n):parents(n){std::iota(parents.begin(),parents.end(),0);}
    int root(int i){while(i!=parents[i]){parents[i]=parents[parents[i]];i=parents[i];}return i;}
    void join(int a,int b){a=root(a);b=root(b);if(a!=b)parents[b]=a;}
};
inline Islands BuildIslands(Mesh half)
{
    Islands out;
    Union sets(half.triangles.size());
    // Weld duplicated UV seams for connectivity only. Keep the original attributes for display.
    std::map<std::array<int,3>,int> point;
    std::vector<int> weld;
    for(const auto& vertex:half.vertices)
    {
        const auto& p=vertex.position;
        auto key=std::array<int,3>{int(std::round(p.x*1.e5)),int(std::round(p.y*1.e5)),int(std::round(p.z*1.e5))};
        weld.push_back(point.emplace(key,int(point.size())).first->second);
    }
    std::unordered_map<uint64_t,int> edges;
    for(int i=0;i<int(half.triangles.size());++i)
    {
        auto ids=half.triangles[i].indices;
        for(int j=0;j<3;++j)
        {
            auto [it,added]=edges.emplace(EdgeKey(weld[ids[j]],weld[ids[(j+1)%3]]),i);
            if(!added)sets.join(i,it->second);
        }
    }
    std::unordered_map<int,int> ids;
    for(int i=0;i<int(half.triangles.size());++i)
    {
        int g=ids.emplace(sets.root(i),int(ids.size())).first->second;
        out.group.push_back(g);
        if(g==int(out.area.size())) out.area.push_back(0.);
        auto t=half.triangles[i].indices;
        auto& v=half.vertices;
        auto n=Cross(Sub(v[t[1]].position,v[t[0]].position),Sub(v[t[2]].position,v[t[0]].position));
        out.area[g]+=std::sqrt(Dot(n,n))*.5;
    }
    out.mesh=PrepareMesh(std::move(half));
    return out;
}
}
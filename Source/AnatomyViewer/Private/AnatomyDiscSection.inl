// Included beside BuildSide so local sections retain the anatomical cap and lumen rules.
namespace
{
using namespace anatomy_disc;
struct FDiscLoop
{
    std::vector<Vec3> points;
    std::vector<Vec2> projection;
    Mesh mask;
    Vec2 lo{1.e30,1.e30},hi{-1.e30,-1.e30};
    int limb = -1, nearGroup = -1, farGroup = -1;
    double distance = 1.e30;
    bool interior = false, touched = false, full = false, completed = false;
};
struct FResolvedDisc
{
    Disc disk;
    bool split, all = false, moving = false;
    Vec3 shift;
    std::vector<FDiscLoop> loops;
    Islands nearSide, farSide;
    std::vector<int> nearShift, farShift;
    unsigned limbMask=0;
    bool limitToLimbs=false;
    FResolvedDisc(const FAnatomyDisc& d)
        : disk(d.Plane,{d.Pivot.X,d.Pivot.Y,d.Pivot.Z},d.RadiusCm*.01),
          split(d.Mode==EAnatomySectionMode::Split), shift(Mul(d.Plane.normal,d.GapCm*.01)) {}
    int movement(Vec3 point, bool positive, int limb=-1) const
    {
        if (!moving || (limitToLimbs && limb>=0 && !(limbMask & (1u<<limb)))) return 0;
        if(all) return positive ? 1 : 0;
        const auto& table=positive ? farShift : nearShift;
        if(table.empty())return 0;
        int group=(positive ? farSide : nearSide).nearest(point);
        return group<0 ? 0 : table[group];
    }
    std::vector<Polygon> aperture(Polygon face) const
    {
        if(all)return {std::move(face)};
        std::vector<Polygon> result;
        std::vector<Polygon> outside;
        Polygon inside=WithinDisc(std::move(face),disk,[&](Polygon p){outside.emplace_back(std::move(p));});
        if(inside.size()>=3)result.emplace_back(std::move(inside));
        for(const auto& loop:loops)
        {
            if(!loop.completed)continue;
            // Clip the remainder to the selected skin domain, including triangle interiors
            // crossing its edge. The outside fragments are disjoint from the user's disc.
            for(const auto& poly:outside)
            {
                Vec2 lo{1.e30,1.e30},hi{-1.e30,-1.e30};
                for(const auto& v:poly)
                {
                    auto p=disk.frame.Project(v.position);
                    lo={std::min(lo.x,p.x),std::min(lo.y,p.y)};
                    hi={std::max(hi.x,p.x),std::max(hi.y,p.y)};
                }
                if(hi.x<loop.lo.x || lo.x>loop.hi.x || hi.y<loop.lo.y || lo.y>loop.hi.y)continue;
                for(const auto& tri:loop.mask.triangles)
                {
                    Vec3 v[3]; Vec2 p[3];
                    for(int j=0;j<3;++j){v[j]=loop.mask.vertices[tri.indices[j]].position;p[j]=disk.frame.Project(v[j]);}
                    if(std::max({p[0].x,p[1].x,p[2].x})<lo.x || std::min({p[0].x,p[1].x,p[2].x})>hi.x ||
                       std::max({p[0].y,p[1].y,p[2].y})<lo.y || std::min({p[0].y,p[1].y,p[2].y})>hi.y)continue;
                    Polygon remainder=poly;
                    for(int j=0;j<3 && remainder.size()>=3;++j)
                    {
                        Vec3 edge=Sub(v[(j+1)%3],v[j]),n=Unit(Cross(edge,disk.plane.normal));
                        Polygon kept,removed;Partition(remainder,{n,Dot(n,v[j])},kept,removed);
                        remainder=std::move(kept);
                    }
                    if(remainder.size()>=3)result.emplace_back(std::move(remainder));
                }
            }
        }
        return result;
    }
};

int BindingLimb(const FAnatomyRig& rig,const FAnatomyBoneWeights& w)
{
    float mass[5]{};
    for(int j=0;j<4;++j)
    {
        if(w.Weights[j]<=0 || !rig.Bones.IsValidIndex(w.Bones[j]))continue;
        const FString& region=rig.Bones[w.Bones[j]].Region;
        int group=4;
        if(region.StartsWith(TEXT("thigh_")) || region.StartsWith(TEXT("calf_")) || region.StartsWith(TEXT("foot_"))) group=region.EndsWith(TEXT("_l"))?2:3;
        if(region.StartsWith(TEXT("upperarm_")) || region.StartsWith(TEXT("forearm_")) || region.StartsWith(TEXT("hand_"))) group=region.EndsWith(TEXT("_l"))?0:1;
        mass[group]+=w.Weights[j];
    }
    int id=int(std::max_element(mass,mass+5)-mass);
    return id==4?-1:id;
}
int LimbAt(const PreparedMesh& skin, const FAnatomyRig* rig, Vec3 p)
{
    if(!rig || rig->SkinPart<0) return -1;
    const auto& bindings=rig->Parts[rig->SkinPart].Surface;
    double best=1.e30; uint32_t vertex=0;
    auto search=[&](auto&& self,uint32_t node)->void{
        const auto& b=skin.tree[node].bounds;
        const auto d=Sub(p,Vec3{std::clamp(p.x,b.lo.x,b.hi.x),std::clamp(p.y,b.lo.y,b.hi.y),std::clamp(p.z,b.lo.z,b.hi.z)});
        if(Dot(d,d)>best)return;
        auto& n=skin.tree[node];
        if(n.left!=missing){self(self,n.left);self(self,n.right);return;}
        for(auto j=n.begin;j<n.end;++j) for(auto id:skin.mesh.triangles[skin.order[j]].indices)
        {
            const auto delta=Sub(skin.mesh.vertices[id].position,p);
            const auto dist=Dot(delta,delta);
            if(dist<best){best=dist;vertex=id;}
        }
    };
    if(skin.tree.empty())return -1;
    search(search,0);
    if(!bindings.IsValidIndex(vertex))return -1;
    const auto& w=bindings[vertex];
    return BindingLimb(*rig,w);

}

void ResolveDisc(FResolvedDisc& d,const PreparedMesh& skin,const FAnatomyRig* rig,int choice,FDiscFeedback& feedback)
{
    if(!d.split)return;
    SectionOptions opt;
    opt.capture_contours=true;
    auto lines=ComputeSection(skin,d.disk.plane,opt);
    std::vector<int> partial;
    for(auto& points:lines.contours)
    {
        auto& l=d.loops.emplace_back();
        l.points=std::move(points);
        l.full=true;
        std::vector<Vec2> polygon;
        int votes[5]{};
        for(size_t j=0;j<l.points.size();++j)
        {
            auto p=l.points[j];
            l.full &= d.disk.radial2(p)<=d.disk.radius*d.disk.radius*.9975923633360985;
            l.distance=std::min(l.distance,SegmentDistance2(d.disk.center,p,l.points[(j+1)%l.points.size()]));
            auto q=d.disk.frame.Project(p); polygon.push_back(q);
            l.lo={std::min(l.lo.x,q.x),std::min(l.lo.y,q.y)};l.hi={std::max(l.hi.x,q.x),std::max(l.hi.y,q.y)};
            if(j%std::max<size_t>(1,l.points.size()/16)==0) ++votes[LimbAt(skin,rig,p)+1];
        }
        l.limb=int(std::max_element(votes,votes+5)-votes)-1;
        // Also detect a disc wholly contained within the section of a solid torso.
        bool interior=Contains(polygon,d.disk.frame.Project(d.disk.center));
        l.projection=std::move(polygon);
        l.touched=interior || l.distance<=d.disk.radius*d.disk.radius;
        l.interior=interior;
        if(l.touched && !l.full && l.limb>=0) partial.push_back(int(d.loops.size()-1));
        if(l.touched && !l.full) feedback.bPartial=true;
    }
    d.all=!d.loops.empty() && !lines.open_components && std::all_of(d.loops.begin(),d.loops.end(),[](const auto& l){return l.full;});
    if(d.all){d.moving=true;feedback.bPartial=false;return;}
    const bool anyFull=std::any_of(d.loops.begin(),d.loops.end(),[](const auto& l){return l.full;});
    int selected=-1;
    if(!anyFull && !partial.empty())
    {
        std::sort(partial.begin(),partial.end(),[&](int a,int b){
            if(d.loops[a].interior!=d.loops[b].interior)return d.loops[a].interior;
            return d.loops[a].distance<d.loops[b].distance;
        });
        const double best=std::sqrt(d.loops[partial.front()].distance);
        for(int idx:partial)
        {
            if(d.loops[idx].interior!=d.loops[partial.front()].interior || std::sqrt(d.loops[idx].distance)>best+.0001)break;
            feedback.Candidates.AddUnique(idx);
        }
        if(feedback.Candidates.Num()==1)selected=feedback.Candidates[0];
        else if(feedback.Candidates.Contains(choice))selected=choice;
        if(selected>=0)
        {
            auto& loop=d.loops[selected];
            loop.completed=FillContours({loop.projection},d.disk.frame,1.e-6,loop.mask) && !loop.mask.triangles.empty();
            feedback.Candidates.Reset();
        }
        TArray<int32> shown = feedback.Candidates;
        if(selected>=0)shown.Add(selected);
        for(int i:shown)
        {
            auto& output=feedback.Outlines.Emplace_GetRef();
            for(auto p:d.loops[i].points)output.Emplace(p.x,p.y,p.z);
        }
    }
    if(!anyFull && selected<0)return;
    d.limitToLimbs=true;
    for(const auto& l:d.loops)if(l.full || l.completed)
    {
        if(l.limb<0)d.limitToLimbs=false;
        else d.limbMask |= 1u<<l.limb;
    }
    opt.capture_contours=false;opt.include_surface=true;
    d.nearSide=BuildIslands(ComputeSection(skin,d.disk.plane,opt).surface);
    d.farSide=BuildIslands(ComputeSection(skin,Reverse(d.disk.plane),opt).surface);
    int n=int(d.nearSide.area.size());
    Union connected(n+d.farSide.area.size());
    for(auto& l:d.loops)
    {
        // Vertex on the cut edge belongs to its adjoining component on both sides.
        l.nearGroup=d.nearSide.nearest(l.points[0]);l.farGroup=d.farSide.nearest(l.points[0]);
        if(l.nearGroup>=0 && l.farGroup>=0 && !l.full && !l.completed)connected.join(l.nearGroup,n+l.farGroup);
    }
    std::vector<double> areas(connected.parents.size());
    for(int i=0;i<n;++i)areas[connected.root(i)]+=d.nearSide.area[i];
    for(int i=0;i<int(d.farSide.area.size());++i)areas[connected.root(i+n)]+=d.farSide.area[i];
    std::vector<int> displacement(areas.size());
    feedback.bPartial=false;
    for(const auto& l:d.loops)
    {
        if(l.touched && !(l.full||l.completed))feedback.bPartial=true;
        if(!(l.full||l.completed) || l.nearGroup<0 || l.farGroup<0)continue;
        int a=connected.root(l.nearGroup), b=connected.root(n+l.farGroup);
        if(a==b){feedback.bPartial=true;continue;}
        if(areas[a]<areas[b])displacement[a]=-1;else displacement[b]=1;
        d.moving=true;
    }
    for(int i=0;i<n;++i)d.nearShift.push_back(displacement[connected.root(i)]);
    for(int i=0;i<int(d.farSide.area.size());++i)d.farShift.push_back(displacement[connected.root(n+i)]);
    if(std::all_of(d.nearShift.begin(),d.nearShift.end(),[](int x){return !x;}))d.nearShift.clear();
    if(std::all_of(d.farShift.begin(),d.farShift.end(),[](int x){return !x;}))d.farShift.clear();
}

struct FFragment { Polygon vertices; Vec3 shift; };
Vec3 Middle(const Polygon& poly)
{
    Vec3 sum{}; for(auto& v:poly)sum=Add(sum,v.position);
    return Mul(sum,1./poly.size());
}
void ApplyDisc(std::vector<FFragment>& next, FFragment fragment,const FResolvedDisc& d, int limb)
{
    if(d.split && !d.moving)
    {
        // Leave a submillimetre kerf at the physical incision; never translate a connected torso.
        if(d.loops.empty() || std::none_of(d.loops.begin(),d.loops.end(),[](auto& l){return l.touched;}))
        {next.push_back(std::move(fragment));return;}
        Polygon below,above,slit,rest;
        Partition(fragment.vertices,d.disk.plane,below,above);
        if(below.size()>=3)next.push_back({std::move(below),fragment.shift});
        auto lip=d.disk.plane;lip.offset+=.00035;
        Partition(above,lip,slit,rest);
        if(rest.size()>=3)next.push_back({std::move(rest),fragment.shift});
        WithinDisc(std::move(slit),d.disk,[&](Polygon v){next.push_back({std::move(v),fragment.shift});});
        return;
    }
    Polygon low,high;
    Partition(fragment.vertices,d.disk.plane,low,high);
    for(int positive=0;positive<2;++positive)
    {
        auto& poly=positive?high:low;
        if(poly.size()<3)continue;
        if(!d.split && positive && d.all) continue;
        if(!d.split && positive)
            WithinDisc(std::move(poly),d.disk,[&](Polygon v){next.push_back({std::move(v),fragment.shift});});
        else
        {
            auto shift=fragment.shift;
            if(d.split)shift=Add(shift,Mul(d.shift,d.movement(Middle(poly),positive!=0,limb)));
            next.push_back({std::move(poly),shift});
        }
    }
}

// All fragments remain in model coordinates until every cut has been applied. Caps use
// the same path, including caps belonging to another cut and the recessed tissue backing.
Mesh Compose(const Mesh& source,const std::vector<FResolvedDisc>& discs,int owner=-1,bool far=false,const std::vector<int>* vertexLimbs=nullptr)
{
    Mesh out;
    std::vector<FFragment> active,next;
    for(const auto& t:source.triangles)
    {
        int limb=-1;
        if(vertexLimbs)
        {
            int a=(*vertexLimbs)[t.indices[0]], b=(*vertexLimbs)[t.indices[1]], c=(*vertexLimbs)[t.indices[2]];
            limb=b==c ? b : a;
        }
        Polygon face;
        for(auto id:t.indices)face.push_back(source.vertices[id]);
        Vec3 shift{};
        active.clear();
        if(owner>=0)
        {
            const auto& d=discs[owner];auto c=Middle(face);
            if(d.split)shift=Mul(d.shift,d.movement(c,far));
            for(auto& patch:d.aperture(std::move(face)))active.push_back({std::move(patch),shift});
        }
        else active.push_back({std::move(face),shift});
        for(int i=0;i<int(discs.size()) && !active.empty();++i)
        {
            if(i==owner)continue;
            next.clear();
            for(auto& fragment:active)ApplyDisc(next,std::move(fragment),discs[i],limb);
            active.swap(next);
        }
        for(auto& fragment:active)Emit(out,fragment.vertices,t.material,fragment.shift);
    }
    return out;
}

FSectionWork CutDiscs(const TArray<FCutPartData>& parts,const TArray<int32>& visible,const TArray<EGapInput>& gaps,
    const TArray<FAnatomyDisc>& input,const FAnatomyRig* rig,int64 revision,bool physical,bool smooth)
{
    FSectionWork work;
    work.bFinite=true;work.bPhysical=physical;work.Revision=revision;work.Feedback.SetNum(input.Num());
    int skin=parts.IndexOfByPredicate([](const auto& p){return p.Kind==TEXT("skin");});
    if(skin==INDEX_NONE)return work;
    std::vector<FResolvedDisc> discs;
    for(int i=0;i<input.Num();++i)
    {
        if(input[i].Mode==EAnatomySectionMode::Off)continue;
        auto& d=discs.emplace_back(input[i]);
        if (input[i].bUnlimited)
        {
            d.all = true;
            d.moving = d.split;
        }
        else ResolveDisc(d,parts[skin].Exterior,rig,input[i].Choice,work.Feedback[i]);
    }
    for(int idx:visible)
    {
        auto& part=parts[idx];
        FSectionWork::FPiece piece{};piece.Part=idx;
        if(!IsApproxFillKind(part.Kind))
        {
            std::vector<int> limbs;
            if(rig && rig->Parts.IsValidIndex(idx) && size_t(rig->Parts[idx].Surface.Num())==part.Exterior.mesh.vertices.size() &&
                std::any_of(discs.begin(),discs.end(),[](const auto& d){return d.limitToLimbs;}))
            {
                limbs.reserve(part.Exterior.mesh.vertices.size());
                for(const auto& binding:rig->Parts[idx].Surface)limbs.push_back(BindingLimb(*rig,binding));
            }
            piece.Mesh.surface=Compose(part.Exterior.mesh,discs,-1,false,limbs.empty()?nullptr:&limbs);
        }
        for(int i=0;physical && i<int(discs.size());++i)
        {
            const auto& d=discs[i];
            if(!IntersectsBounds(part.Bounds,d.disk.plane))continue;
            const int sides=d.split && d.moving ? 2 : 1;
            for(int side=0;side<sides;++side)
            {
                if(d.split && d.moving && Dot(d.shift,d.shift)<=1.e-8)continue;
                auto cut=BuildSide(part,side?Reverse(d.disk.plane):d.disk.plane,false,false,false,!smooth);
                AppendCap(piece.Mesh.cap,Compose(cut.cap,discs,i,side!=0));
                piece.Mesh.open_components+=cut.open_components;
            }
        }
        work.Pieces.Add(MoveTemp(piece));
    }
    if(!gaps.IsEmpty())for(int i=0;i<int(discs.size());++i)
    {
        const auto& d=discs[i];
        if(d.split && d.moving && Dot(d.shift,d.shift)<=1.e-8)continue;
        // Reuse recessed sampling and lumen masks on both faces.
        auto backing=CutParts(parts,{},gaps,d.disk.plane,revision,true,d.split && d.moving,false);
        AppendCap(work.Gap,Compose(backing.Gap,discs,i,false));
        AppendCap(work.Gap,Compose(backing.PositiveGap,discs,i,true));
    }
    return work;
}
}

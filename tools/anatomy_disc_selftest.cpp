#include "../Source/AnatomyViewer/Private/AnatomyDiscGeometry.h"
#include <iostream>
#include <stdexcept>

using namespace anatomy_disc;
double Area3(const Polygon& polygon)
{
    double area=0.;
    for(size_t i=1;i+1<polygon.size();++i)
    {
        auto n=Cross(Sub(polygon[i].position,polygon[0].position),Sub(polygon[i+1].position,polygon[0].position));
        area+=.5*std::sqrt(Dot(n,n));
    }
    return area;
}
void Check(bool value,const char* reason){if(!value){std::cerr<<reason<<"\n";std::exit(1);}}
Vertex V(double x,double y,double z){return {{x,y,z},{0,0,1},{x,y}};}
int main()
{
    Disc d({{0,0,1},0.},{.2,-.3,0.},.1);
    Polygon triangle{V(-1,-1,0.),V(2,-1,0.),V(0,2,0.)};
    double outside=0.;
    auto cap=WithinDisc(triangle,d,[&](const Polygon& p){outside+=Area3(p);});
    Check(cap.size()==Sides,"disc wholly within one triangle must be found");
    Check(std::abs(Area3(cap)+outside-Area3(triangle))<1.e-10,"radial clipping lost area");
    for(auto v:cap)Check(d.radial2(v.position)<=.01000000001,"cap outside the user radius");
    Disc flipped(Reverse(d.plane),d.center,d.radius);
    auto other=WithinDisc(triangle,flipped,[](auto){});
    Check(std::abs(Area3(other)-Area3(cap))<1.e-12,"turning plane changed its aperture");
    Polygon remote{V(1,1,1),V(2,1,1),V(1,2,1)};
    size_t retained=0;
    Check(WithinDisc(remote,d,[&](auto p){retained=p.size();}).empty() && retained==3,"disc miss removed an exterior triangle");
    Polygon steep{V(0,0,-1),V(.5,0,1),V(0,.6,1)},a,b;
    Partition(steep,d.plane,a,b);
    Check(std::abs(Area3(a)+Area3(b)-Area3(steep))<1.e-10,"plane split lost area");
    Mesh two;
    Emit(two,{V(0,0,0),V(.2,0,0),V(.2,.2,0)},0);
    Emit(two,{V(0,0,0),V(.2,.2,0),V(0,.2,0)},0);
    Emit(two,{V(.3,0,0),V(.5,0,0),V(.5,.2,0)},0);
    auto islands=BuildIslands(std::move(two));
    Check(islands.area.size()==2,"UV seams must not create extra islands");
    Check(islands.nearest({.1,.1,.001})!=islands.nearest({.49,.1,.001}),"close limbs merged");
    std::cout<<"PASS: enclosed aperture, area conservation, bounded cap, flip, miss, inclined split, seam weld and separate islands\n";
}

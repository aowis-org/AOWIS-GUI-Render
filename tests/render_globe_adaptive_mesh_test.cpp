#include "map/render/map_globe_adaptive_mesh.h"

#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <utility>

using MapGlobeAdaptiveMesh::Point;
using MapGlobeAdaptiveMesh::Result;
using MapGlobeAdaptiveMesh::build;

static void check(bool condition, const char *message)
{
    if (!condition) { std::fprintf(stderr,"FAIL: %s\n",message); std::exit(1); }
}

static std::vector<Point> grid(int n)
{
    std::vector<Point> points;
    for (int y=0; y<=n; ++y)
        for (int x=0; x<=n; ++x)
            points.push_back({double(x)*100,double(y)*100,2.0*x-y});
    return points;
}

// Independent topological verification. Every internal edge must be shared
// exactly twice; all exterior unit segments exactly once. No T-junctions.
static void topology(const Result &r, int n)
{
    check(r.valid && r.indices.size()%3==0,"valid triangle list");
    std::map<std::pair<int,int>,int> edges;
    int double_area=0;
    for (std::size_t i=0; i<r.indices.size(); i+=3)
    {
        const int a=r.indices[i], b=r.indices[i+1], c=r.indices[i+2];
        check(a<(n+1)*(n+1) && b<(n+1)*(n+1) && c<(n+1)*(n+1),"index range");
        const int ax=a%(n+1), ay=a/(n+1), bx=b%(n+1), by=b/(n+1), cx=c%(n+1), cy=c/(n+1);
        const int area=(bx-ax)*(cy-ay)-(by-ay)*(cx-ax);
        check(area<0,"consistent nondegenerate winding");
        double_area-=area;
        ++edges[std::minmax(a,b)]; ++edges[std::minmax(b,c)]; ++edges[std::minmax(c,a)];
    }
    check(double_area==2*n*n,"full grid area");
    int outer=0;
    for (const std::pair<const std::pair<int,int>,int> &entry : edges)
    {
        const int a=entry.first.first, b=entry.first.second;
        const int ax=a%(n+1), ay=a/(n+1), bx=b%(n+1), by=b/(n+1);
        const bool boundary=(ax==bx && (ax==0 || ax==n)) || (ay==by && (ay==0 || ay==n));
        check(entry.second==(boundary?1:2),"edge incidence / no hanging vertices");
        if (boundary) { check(std::abs(ax-bx)+std::abs(ay-by)==1,"full perimeter preserved"); ++outer; }
    }
    check(outer==4*n,"all border segments retained");
}

static Point reference(const std::vector<Point> &p,int n,double x,double y)
{
    const int ix=std::min(int(x),n-1), iy=std::min(int(y),n-1);
    const double u=x-ix,v=y-iy;
    const Point nw=p[iy*(n+1)+ix], ne=p[iy*(n+1)+ix+1];
    const Point sw=p[(iy+1)*(n+1)+ix], se=p[(iy+1)*(n+1)+ix+1];
    const double w[4]={std::max(0.0,1-u-v),std::min(u,1-v),std::min(v,1-u),std::max(0.0,u+v-1)};
    return {nw.x*w[0]+ne.x*w[1]+sw.x*w[2]+se.x*w[3],
            nw.y*w[0]+ne.y*w[1]+sw.y*w[2]+se.y*w[3],
            nw.z*w[0]+ne.z*w[1]+sw.z*w[2]+se.z*w[3]};
}

// Independent dense barycentric sampling inside every emitted triangle.
static void errorCheck(const Result &r,const std::vector<Point> &p,int n,double tolerance)
{
    check(r.maximum_error_m<=tolerance,"reported tolerance");
    double measured=0;
    for (std::size_t i=0;i<r.indices.size();i+=3)
    {
        const int a=r.indices[i],b=r.indices[i+1],c=r.indices[i+2];
        const int steps=2*std::max({std::abs(a%(n+1)-b%(n+1)),std::abs(a/(n+1)-b/(n+1)),
            std::abs(a%(n+1)-c%(n+1)),std::abs(a/(n+1)-c/(n+1)),
            std::abs(b%(n+1)-c%(n+1)),std::abs(b/(n+1)-c/(n+1)),1});
        for (int j=0;j<=steps;++j)
            for (int k=0;k<=steps-j;++k)
            {
                const double v=double(j)/steps,w=double(k)/steps,u=1-v-w;
                const double x=u*(a%(n+1))+v*(b%(n+1))+w*(c%(n+1));
                const double y=u*(a/(n+1))+v*(b/(n+1))+w*(c/(n+1));
                const Point q{u*p[a].x+v*p[b].x+w*p[c].x,u*p[a].y+v*p[b].y+w*p[c].y,u*p[a].z+v*p[b].z+w*p[c].z};
                measured=std::max(measured,MapGlobeAdaptiveMesh::distance(q,reference(p,n,x,y)));
            }
    }
    check(measured<=r.maximum_error_m+1e-7,"independent continuous samples fit reported maximum");
}

int main()
{
    constexpr int n=64;
    std::vector<Point> p=grid(n);
    const Result flat=build(n,p,1.0);
    topology(flat,n); errorCheck(flat,p,n,1.0);
    check(flat.indices.size()/3==256,"planar terrain uses one fan");
    const Result full=build(n,p,0);
    topology(full,n);
    check(full.indices.size()/3==8192 && full.maximum_error_m==0,"disabled exact regular topology");
    check(full.indices[0]==0 && full.indices[1]==65 && full.indices[2]==1,"reference diagonal");
    p[13*65+27].z+=4500;
    p[45*65+40].z-=1200;
    const Result peaks=build(n,p,2);
    topology(peaks,n); errorCheck(peaks,p,n,2);
    check(std::find(peaks.indices.begin(),peaks.indices.end(),13*65+27)!=peaks.indices.end(),"isolated summit retained");
    check(std::find(peaks.indices.begin(),peaks.indices.end(),45*65+40)!=peaks.indices.end(),"isolated valley retained");
    check(peaks.indices.size()<full.indices.size()/2,"localized relief saves triangles");
    std::printf("64-cell surface triangles: regular=%zu planar=%zu isolated summit/valley=%zu\n",full.indices.size()/3,flat.indices.size()/3,peaks.indices.size()/3);
    p=grid(n);
    for (int y=0;y<=n;++y)
        for (int x=0;x<=n;++x)
        {
            Point &q=p[y*65+x];
            q.z+=0.025*((x-32)*(x-32)+(y-32)*(y-32)); // curvature
            q.z+=100*std::sin(x*0.21)*std::cos(y*0.14); // terrain
            q.x+=0.03*y*y; // position error is not just vertical
        }
    std::size_t previous=full.indices.size();
    for (double tolerance : {0.5,2.0,8.0,32.0})
    {
        const Result r=build(n,p,tolerance);
        topology(r,n); errorCheck(r,p,n,tolerance);
        check(r.indices.size()<=previous,"looser tolerance never increases triangles");
        check(r.indices==build(n,p,tolerance).indices,"deterministic mesh");
        previous=r.indices.size();
        std::printf("curved relief tolerance %.1f m: %zu triangles, max %.6f m\n",tolerance,r.indices.size()/3,r.maximum_error_m);
    }
    // A constant elevation is not a planar ECEF surface. Curvature alone
    // must force refinement when a positional tolerance is exceeded.
    p=grid(n);
    for (Point &q:p) q.z=-(q.x*q.x+q.y*q.y)/(2*6378137.0);
    check(build(n,p,0.01).indices.size()>flat.indices.size(),"curvature is measured");
    p[0].z=std::numeric_limits<double>::quiet_NaN();
    check(!build(n,p,1).valid,"missing positions fail closed");
    check(!build(3,grid(3),1).valid,"non power-of-two rejected");
    check(!build(64,grid(32),1).valid,"wrong size rejected");
    check(!build(n,grid(n),-1).valid,"negative tolerance rejected");
    check(!build(n,grid(n),std::numeric_limits<double>::infinity()).valid,"infinite tolerance rejected");
    for (int size : {1,2,4,8,16,32}) topology(build(size,grid(size),1),size);
}

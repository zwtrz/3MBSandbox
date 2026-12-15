#pragma once
#include "building_plan.hpp"
#include <span>

namespace cg::net {
// A plan-local field rebuilt from the physical shapes of one loaded lot.
// Holes are impassable except via the explicit approach-to-landing links.
// Use four neighbours only. A diagonal through two expanded corners is unsafe.
struct WalkFloor {
    static constexpr float pitch=.10f;
    static constexpr float radius=playerRadius+.025f;
    using Rect=detail::PlanRect;
    float x0{},z0{},y{};
    int width{},depth{};
    std::vector<int> parent;
    std::vector<Id> obstacle;
    std::vector<std::pair<Id,Rect>> boxes;
    std::vector<Vec3> missing;
    Vec3 origin{},exit{};
    unsigned level{};

    Vec3 point(int i) const {return {x0+pitch*(i%width),y,z0+pitch*(i/width)};}
    int index(Vec3 p) const {
        const int x=int(std::round((p.x-x0)/pitch)),z=int(std::round((p.z-z0)/pitch));
        return x>=0&&x<width&&z>=0&&z<depth?z*width+x:-1;
    }
    void block(Rect r,Id source){
        const int left=std::max(0,int(std::ceil((r.x0-radius-x0)/pitch)));
        const int right=std::min(width-1,int(std::floor((r.x1+radius-x0)/pitch)));
        const int first=std::max(0,int(std::ceil((r.z0-radius-z0)/pitch)));
        const int last=std::min(depth-1,int(std::floor((r.z1+radius-z0)/pitch)));
        for(int z=first;z<=last;++z)for(int x=left;x<=right;++x)
            obstacle[z*width+x]=source;
    }
    int reachable(Vec3 p,float tolerance=.16f) const {
        int best=-1;
        const int center=index(p);
        if(center<0)return -1;
        const int n=int(std::ceil(tolerance/pitch));
        for(int j=-n;j<=n;++j)for(int i=-n;i<=n;++i){
            const int k=center+j*width+i;
            if(k<0||k>=int(parent.size())||parent[k]<0)continue;
            const auto v=point(k)-p;
            const float d=std::hypot(v.x,v.z);
            if(d<=tolerance){tolerance=d;best=k;}
        }
        return best;
    }
    std::vector<Vec3> path(int cell) const {
        std::vector<Vec3> out;
        if(cell<0||parent[cell]<0)return out;
        for(int i=cell;;i=parent[i]){
            const int j=parent[i];
            if(i==cell||i==j||i-j!=j-parent[j])out.push_back(point(i));
            if(i==j)break;
        }
        std::reverse(out.begin(),out.end());
        return out;
    }
    int roomPoint(Rect q) const {
        const Vec3 middle{q.midX(),y,q.midZ()};
        int chosen=-1;
        float distance=1e6f;
        for(int i=0;i<int(parent.size());++i)if(parent[i]>=0){
            const auto p=point(i);
            if(!q.containsXZ(p.x,p.z,radius))continue;
            const float d=dot(p-middle,p-middle);
            if(d<distance){distance=d;chosen=i;}
        }
        return chosen;
    }

    WalkFloor(const NetworkLot& lot,const detail::BuildingPlan& bp,unsigned f,std::span<const Entity> shapes):level(f){
        const auto r=bp.envelope;
        x0=r.x0;z0=r.z0;y=detail::kFloorBase+f*detail::kFloorStep;
        width=int(r.width()/pitch)+1;depth=int(r.depth()/pitch)+1;
        parent.assign(width*depth,-1);
        obstacle.assign(parent.size(),0);
        for(int i=0;i<int(parent.size());++i){
            const auto p=point(i);
            if(!bp.pointIndoors(f,p.x,p.z))obstacle[i]=1;
        }
        const auto inverse=yawRotation(-lot.yaw);
        for(const auto& e:shapes){
            if(e.role==Role::Decor||e.role==Role::Door)continue; // conditional front portal
            const auto c=rotate(inverse,e.pose.p-lot.center);
            const auto axis=[&](Vec3 v){return rotate(inverse,rotate(e.pose.q,v));};
            const auto a=axis({e.half.x,0,0}),b=axis({0,e.half.y,0}),d=axis({0,0,e.half.z});
            const auto sum=[](float i,float j,float k){return std::abs(i)+std::abs(j)+std::abs(k);};
            const float h=sum(a.y,b.y,d.y);
            if(c.y+h<=y+.015f||c.y-h>=y+2*(standingHalfSegment+playerRadius)+.015f)continue;
            const float w=sum(a.x,b.x,d.x),l=sum(a.z,b.z,d.z);
            Rect box{c.x-w,c.x+w,c.z-l,c.z+l};
            boxes.emplace_back(e.id,box);block(box,e.id);
        }
        origin={0,y,bp.core.z0+.46f};
        if(f){
            const auto hole=bp.stairwell(f-1);
            block(hole,2);
            origin={hole.midX(),y,f%2?hole.z1+.53f:hole.z0-.53f};
        }
        exit=origin;
        if(f+1<bp.floors){
            const auto flight=bp.stairwell(f);
            block(flight,2);
            exit={flight.midX(),y,f%2?flight.z1+.53f:flight.z0-.53f};
        }
        std::vector<int> open;
        const int start=index(origin);
        if(start>=0&&!obstacle[start]){parent[start]=start;open.push_back(start);}
        else missing.push_back(origin);
        for(size_t i=0;i<open.size();++i){
            const int u=open[i];
            for(const int j:{-width,-1,1,width}){
                const int v=u+j;
                if(v<0||v>=int(parent.size())||obstacle[v]||parent[v]>=0)continue;
                if(std::abs(u%width-v%width)>1)continue;
                parent[v]=u;open.push_back(v);
            }
        }
        if(reachable(exit)<0)missing.push_back(exit);
        for(const auto& room:bp.rooms)if(room.floor==f&&roomPoint(room.rect)<0)
            missing.push_back({room.rect.midX(),y,room.rect.midZ()});
        for(const auto& p:bp.partitions)if(p.floor==f&&p.hasDoorway){
            const Vec3 anchor=p.alongX?Vec3{p.doorMid,y,p.coord}:Vec3{p.coord,y,p.doorMid};
            if(reachable(anchor)<0)missing.push_back(anchor);
        }
    }
};
}

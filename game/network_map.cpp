#include "network_map.hpp"
#include "world_network.hpp"

namespace cg {
float mapSpan(float zoom){return 672.f*std::exp2(-.82f*zoom);}
bool inMap(float x,float y){return x>=mapX&&x<mapX+mapW&&y>=mapY&&y<mapY+mapH;}

void NetworkMapSurvey::clear(){
    bounds.reset();
    settlements.clear();
    pois.clear();
}

void NetworkMapSurvey::append(Overlay& overlay,const World& world,const std::set<ChunkKey>& explored,
                              Vec3 center,float span) const{
    const Vec3 half{span*.5f,0,span*.5f};
    const Vec3 low=center-half,high=center+half;
    const auto visible=std::pair{chunkAt(low),chunkAt(high)};
    if(bounds!=visible){
        bounds=visible;
        const auto [a,b]=visible;
        settlements=world.settlementsInBounds({a.x*chunkSize,0,a.z*chunkSize},
                                             {(b.x+1)*chunkSize,0,(b.z+1)*chunkSize});
    }
    const auto first=net::regionOfPoint(low.x,low.z),last=net::regionOfPoint(high.x,high.z);
    std::erase_if(pois,[&](const auto& entry){
        const auto [x,z]=entry.first;
        return x<first.first||x>last.first||z<first.second||z>last.second;
    });
    for(int z=first.second;z<=last.second;++z)for(int x=first.first;x<=last.first;++x){
        const auto [entry,inserted]=pois.try_emplace({x,z});
        constexpr float regionMid=net::regionOriginChunkOffset*chunkSize+net::regionSize*.5f;
        if(inserted)entry->second=world.networkPois({x*net::regionSize+regionMid,0,z*net::regionSize+regionMid});
    }
    auto screen=[&](Vec3 p){
        return Vec3{mapX+mapW*(p.x-low.x)/span,mapY+mapH*(high.z-p.z)/span,0};
    };
    auto mark=[&](Vec3 pos,float w,float h,Vec3 color){
        float x0=std::max(mapX,pos.x-w*.5f),x1=std::min(mapX+mapW,pos.x+w*.5f);
        float y0=std::max(mapY,pos.y-h*.5f),y1=std::min(mapY+mapH,pos.y+h*.5f);
        if(x0<x1&&y0<y1)overlay.rectangles.push_back({x0,y0,x1-x0,y1-y0,color});
    };
    std::vector<OverlayRect> labels;
    auto label=[&](const std::string& name,Vec3 pos,bool accent){
        constexpr float height=.023f;
        const float width=.0084f*float(name.size());
        if(width>mapW||pos.y<mapY||pos.y+height>mapY+mapH)return;
        const float x=std::clamp(pos.x-width*.5f,mapX,mapX+mapW-width);
        for(float offset:{0.f,height,-height,2*height,-2*height}){
            const float y=pos.y+offset;
            if(y<mapY||y+height>mapY+mapH)continue;
            if(std::any_of(labels.begin(),labels.end(),[&](const auto& other){
                return x<other.x+other.w&&x+width>other.x&&y<other.y+other.h&&y+height>other.y;
            }))continue;
            labels.push_back({x,y,width,height,{}});
            overlay.lines.push_back({name,x,y,accent});
            break;
        }
    };
    for(const auto& settlement:settlements){
        const auto c=settlement.center;
        const float radius=settlement.radius;
        const auto a=chunkAt(c-Vec3{radius,0,radius}),b=chunkAt(c+Vec3{radius,0,radius});
        bool discovered=false;
        for(int z=a.z;z<=b.z&&!discovered;++z)for(int x=a.x;x<=b.x&&!discovered;++x){
            const float dx=c.x-std::clamp(c.x,x*chunkSize,(x+1)*chunkSize);
            const float dz=c.z-std::clamp(c.z,z*chunkSize,(z+1)*chunkSize);
            discovered=dx*dx+dz*dz<=radius*radius&&explored.contains({x,z});
        }
        if(!discovered)continue;
        for(int i=0;i<64;++i){
            const float angle=i*(6.2831853f/64.f);
            mark(screen(c+Vec3{std::cos(angle)*radius,0,std::sin(angle)*radius}),
                 .0024f,.0043f,{.57f,.65f,.46f});
        }
        const Vec3 pos=screen(c);
        const bool major=settlement.type<=SettlementType::Town;
        if(inMap(pos.x,pos.y)&&(major||span<=360.f))label(settlement.name,pos,false);
    }
    for(const auto& entry:pois)for(const auto& poi:entry.second){
        if(!explored.contains(chunkAt(poi.npcPos)))continue;
        const Vec3 pos=screen(poi.npcPos);
        if(!inMap(pos.x,pos.y))continue;
        const bool shop=poi.kind==NetworkPoiInfo::Kind::Shopkeeper;
        mark(pos,.008f,.014f,{.025f,.035f,.05f});
        mark(pos,.005f,.009f,shop?Vec3{.47f,.82f,1.f}:Vec3{.74f,.84f,.62f});
        if(span<=260.f)label(poi.label,pos+Vec3{0,.012f,0},shop);
    }
}
}

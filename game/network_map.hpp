#pragma once
#include "renderer.hpp"
#include "world.hpp"
#include <map>
#include <optional>
#include <set>

namespace cg {
inline constexpr float mapX=.33125f,mapY=.165f,mapW=.3375f,mapH=.60f;
float mapSpan(float zoom);
bool inMap(float x,float y);

struct NetworkMapSurvey {
    void clear();
    void append(Overlay&,const World&,const std::set<ChunkKey>& explored,
                Vec3 center,float span) const;
private:
    mutable std::optional<std::pair<ChunkKey,ChunkKey>> bounds;
    mutable std::vector<SettlementInfo> settlements;
    mutable std::map<std::pair<int,int>,std::vector<NetworkPoiInfo>> pois;
};
}

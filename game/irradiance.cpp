#include "irradiance.hpp"

namespace cg {
void Irradiance::invalidate(Vec3 point,float radius){
    const float range=radius+8;
    std::erase_if(cache,[&](const auto& item){return length(position(item.first)-point)<range;});
}
void Irradiance::invalidateChunk(ChunkKey key){
    const float x=key.x*chunkSize,z=key.z*chunkSize;
    std::erase_if(cache,[&](const auto& item){
        const auto p=position(item.first);
        const float dx=p.x-std::clamp(p.x,x,x+chunkSize);
        const float dz=p.z-std::clamp(p.z,z,z+chunkSize);
        return dx*dx+dz*dz<64;
    });
}
void Irradiance::update(const Physics& phy,Vec3 eye,Vec3 sun,const std::array<Vec3,12>& palette){
    origin={int(std::floor(eye.x/spacing.x))-4,int(std::floor(eye.y/spacing.y))-2,int(std::floor(eye.z/spacing.z))-4};
    if(cache.size()>2000)std::erase_if(cache,[&](const auto& item){return length(position(item.first)-eye)>13;});
    auto cell=[&](unsigned i){return Key{origin.x+int(i%width),origin.y+int(i/width%height),origin.z+int(i/(width*height))};};
    rays=valid=0;
    constexpr unsigned goal=16;
    constexpr unsigned firstBatch=4;
    for(unsigned inspected=0,sampled=0; inspected<cells && sampled<16; ++inspected){
        const auto key=cell((cursor++)%cells);
        auto& probe=cache[key];
        if(probe.count>=goal)continue;
        const unsigned batch=probe.count<firstBatch?firstBatch-probe.count:1;
        for(unsigned n=0;n<batch && sampled<16;++n){
            const unsigned index=probe.count++;
            const unsigned stratum=(index*7)%goal;
            const float y=1.f-2.f*(stratum+.5f)/goal;
            const float phi=index*2.39996323f;
            const float circle=std::sqrt(std::max(0.f,1-y*y));
            const Vec3 direction{std::cos(phi)*circle,y,std::sin(phi)*circle};
            const auto hit=phy.ray(position(key),direction,8);++rays;++sampled;
            Vec3 radiance{.10f,.095f,.09f};
            if(!hit.id)radiance= direction.y>0?Vec3{.36f,.46f,.58f}:Vec3{.12f,.12f,.11f};
            else if(hit.distance>.07f){
                const auto albedo=palette[size_t(hit.material)];
                const float direct=std::max(0.f,dot(hit.normal,sun));
                float lit=0;
                if(direct>0){
                    ++rays;
                    if(!phy.ray(hit.point+hit.normal*.045f,sun,20).id)lit=direct;
                }
                radiance={albedo.x*hit.tint.x*(.13f+.43f*lit),albedo.y*hit.tint.y*(.13f+.40f*lit),
                          albedo.z*hit.tint.z*(.13f+.32f*lit)};
            }
            probe.sum[0]=probe.sum[0]+radiance;
            probe.sum[1]=probe.sum[1]+radiance*direction.x;
            probe.sum[2]=probe.sum[2]+radiance*direction.y;
            probe.sum[3]=probe.sum[3]+radiance*direction.z;
        }
    }
    for(unsigned cellIndex=0;cellIndex<cells;++cellIndex){
        const auto found=cache.find(cell(cellIndex));
        const unsigned samples=found==cache.end()?0:found->second.count;
        const float weight=samples>=4?std::min(1.f,float(samples)/goal):0;
        if(weight>0)++valid;
        for(unsigned band=0;band<4;++band){
            const auto v=weight>0?found->second.sum[band]*(weight*(band?1.25f:1.f)/samples):Vec3{};
            data[band][cellIndex]={v.x,v.y,v.z,weight};
        }
    }
}
}

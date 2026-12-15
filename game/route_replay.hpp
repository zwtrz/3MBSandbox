#pragma once

#include "session.hpp"

namespace cg {
// Steering inputs used only by the native route replays. Keep the original
// waypoints and make room for live traffic using the same controls as a player.
class RouteReplayDriver {
public:
    std::optional<Vec3> legOrigin;
    Input drive(Session& game, Vec3 target, float cruise, float turnSpeed, float steeringGain, float throttleGain){
        const auto motion=game.inspect(carId);
        const auto forward=rotate(motion.pose.q,{0,0,1});
        const float speed=game.traffic().speed;
        auto travel=target-motion.pose.p;travel.y=0.f;
        if(networkWorld(game.generation())){
            const float distance=length(travel);
            if(length(target-previousTarget)>.2f){
                starting=previousTarget.x==1.e6f;
                // The car can finish the previous leg metres off-centre.
                // Use the surveyed node for the lane, never the parked pose.
                straight=starting?(legOrigin?target-*legOrigin:travel):target-previousTarget;
                straight.y=0.f;
                // Two lookahead lengths leave enough room for lane tracking
                // on short town blocks as well as regional links.
                if(length(straight)<(starting||legOrigin?16.f:2.f*chunkSize))straight={};
                else straight=unit(straight);
                bestDistance=distance;stale=0;previousTarget=target;
            }
            else if(distance<bestDistance-.30f){bestDistance=distance;stale=0;}
            else ++stale;
            if(refresh++%6==0)game.trafficVehicles(cars);
            // Aiming at a centreline waypoint a block away leaves a car
            // exiting a turn in the oncoming lane. Track the right lane
            // locally and blend back to the waypoint before the next turn.
            const bool inLane=dot(straight,travel)>5.f&&dot(forward,straight)>.55f;
            if(inLane&&!reverse){
                const Vec3 right{straight.z,0,-straight.x};
                const float offset=1.17f*std::clamp((distance-5.f)/6.f,0.f,1.f);
                travel=straight*std::min(7.f,dot(straight,travel))+right*(dot(travel,right)+offset);
                float requested=cruise;
                for(const auto& car:cars)if(car.physical){
                    const auto d=car.motion.pose.p-motion.pose.p;
                    // Test the upcoming lane, not the current lateral error. A car
                    // waiting opposite a turn must leave room to finish steering.
                    const float across=dot(d,right);
                    // On unsurveyed starts protect the current arc instead.
                    const float lane=starting&&!legOrigin?0.f:dot(target-motion.pose.p,right)+offset;
                    if(dot(d,straight)>.5f&&std::abs(across-lane)<1.85f&&std::abs(d.y)<1.4f)
                        requested=std::min(requested,std::max(0.f,(dot(d,straight)-4.8f)*1.25f));
                    else if(!starting&&dot(d,straight)>0&&dot(d,straight)<9.f&&std::abs(across)<1.85f)
                        requested=std::min(requested,turnSpeed);
                }
                if(requested<.15f&&stale<260)return {.jump=true};
                cruise=requested;
                passing=0;
            }
            const auto approach=unit(travel);
            const Vec3 side{approach.z,0,-approach.x};
            float nearest=10.f;
            float preferred=0.f;
            for(const auto& car:cars){
                if(!car.physical)continue;
                const auto separation=car.motion.pose.p-motion.pose.p;
                const float ahead=dot(separation,approach), across=dot(separation,side);
                if(std::abs(separation.y)>.95f||ahead<.25f||ahead>nearest||std::abs(across)>2.5f)continue;
                nearest=ahead;preferred=across>.30f?-1.f:1.f;
            }
            if(reverse){
                --reverse;
                return {.forward=-.52f,.side=reverse>43?0.f:reverseSteer};
            }
            if(std::abs(speed)<.40f&&distance>1.8f)++blocked;else blocked=0;
            if(blocked>=70||stale>=260){
                blocked=stale=0;bestDistance=distance;reverse=80;passing=preferred!=0.f?82:0;
                avoid=avoid!=0.f?-avoid:preferred;
                const float turn=std::remainder(std::atan2(travel.x,travel.z)-std::atan2(forward.x,forward.z),6.2831853f);
                reverseSteer=preferred!=0.f?-avoid*.73f:std::clamp(-turn,-.90f,.90f);
                return {.forward=-.52f};
            }
            if(inLane)preferred=0.f;
            if(preferred!=0.f&&passing==0){avoid=preferred;passing=32;}
            if(passing){
                --passing;
                travel=travel+side*(avoid*std::clamp(5.6f-nearest,.9f,3.1f));
                cruise=std::min(cruise,4.1f);
            }else avoid=0.f;
        }
        const float turn=std::remainder(std::atan2(travel.x,travel.z)-std::atan2(forward.x,forward.z),6.2831853f);
        const float requested=std::abs(turn)>.45f?turnSpeed:cruise;
        return {.forward=std::clamp((requested-speed)*throttleGain,-.65f,.88f),
                .side=std::clamp(turn*steeringGain,-1.f,1.f)};
    }
private:
    std::vector<TrafficVehicle> cars;
    unsigned refresh{},blocked{},reverse{},passing{},stale{};
    bool starting{};
    Vec3 straight{},previousTarget{1.e6f,0,0};
    float avoid{},bestDistance{},reverseSteer{};
};
}

// Console probe for the historical room's real window key handlers and fixed tick.
// Override E11_ROOM_SOURCE with a historical main.cpp to replay the same inputs.
#ifndef E11_ROOM_SOURCE
#define E11_ROOM_SOURCE "../experiments/e11_physics_playground/main.cpp"
#endif
#include E11_ROOM_SOURCE

int main() {
    j::RegisterDefaultAllocator();
    j::Factory::sInstance=new j::Factory(); j::RegisterTypes();
    gPhysics=std::make_unique<PhysicsWorld>(); gInput.focused=true;
    constexpr float dt=1.f/60;
    auto tick=[] { HandleInput(); PhysicsStep(gState,dt); };
    auto press=[](char key) {
        WndProc(nullptr,WM_KEYDOWN,key,0); WndProc(nullptr,WM_KEYUP,key,0);
    };
    auto& bodies=gPhysics->physics.GetBodyInterface();
    bool passed=true;
    for (bool walking : {false,true}) {
        gPhysics->reset(); gState={}; gState.player={1,1.65f,-1.8f};
        gPhysics->sync(gState);
        for (int i=0;i<180;++i) tick();
        gState.pitch=std::atan2(gState.object.y-gState.player.y,gState.object.z-gState.player.z);
        const bool asleep=!bodies.IsActive(gPhysics->object);
        if (walking) WndProc(nullptr,WM_KEYDOWN,'W',0);
        press('F'); tick();
        const bool selected=gState.grabbed, active=bodies.IsActive(gPhysics->object);
        WndProc(nullptr,WM_KEYUP,'W',0);
        ApplyMouseDelta(gState,0,static_cast<LONG>(std::lround(gState.pitch/kMouseRadiansPerPixel)));
        int lastOutside=0;
        float error=0;
        for (int i=1;i<=120;++i) {
            tick();
            const auto f=Forward();
            const j::Vec3 target(gState.player.x+1.35f*f.x,gState.player.y+1.35f*f.y,gState.player.z+1.35f*f.z);
            error=(target-bodies.GetPosition(gPhysics->object)).Length();
            if (error>.04f) lastOutside=i;
        }
        press('F'); tick();
        bool dropped=!gState.grabbed;
        press('F'); tick();
        bool reacquired=gState.grabbed;
        press('G'); tick();
        bool thrown=!gState.grabbed && gState.velocity.z>5;
        press('F'); tick();
        bool caught=gState.grabbed;
        std::cout<<"walking="<<walking<<" initial_sleep="<<asleep<<" selected="<<selected<<" active_first="<<active
                 <<" error_2s_m="<<error<<" settle_4cm_s="<<(lastOutside==120 ? -1.f : (lastOutside+1)*dt)
                 <<" drop="<<dropped<<" reacquire="<<reacquired<<" thrown="<<thrown<<" catch="<<caught<<'\n';
        passed &= asleep && selected && active && error<.04f && lastOutside<36 && dropped && reacquired && thrown && caught;
    }
    gPhysics.reset(); j::UnregisterTypes(); delete j::Factory::sInstance; j::Factory::sInstance=nullptr;
    return passed ? 0 : 1;
}


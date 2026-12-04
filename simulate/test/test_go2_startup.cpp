#include "go2_startup.hpp"
#include <unitree/idl/go2/LowCmd_.hpp>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

using Packet=unitree_go::msg::dds_::LowCmd_;
void require(bool ok,const char* message) {if(!ok) throw std::runtime_error(message);}
double tilt(const mjData* d) {
    return std::acos(std::clamp(1-2*(d->qpos[4]*d->qpos[4]+d->qpos[5]*d->qpos[5]),-1.,1.));
}
int main(int argc,char** argv) try {
    require(argc==2,"usage: go2_startup_test FLAT_SCENE");
    if(const char* plugins=std::getenv("MUJOCO_PLUGIN_DIR")) mj_loadAllPluginLibraries(plugins,nullptr);
    char error[1024];auto* m=mj_loadXML(argv[1],nullptr,error,sizeof(error));require(m,error);
    auto* d=mj_makeData(m);m->opt.timestep=.001;
    require(hasGo2Home(m),"expected Go2 home keyframe");
    ActuatorBridge<Packet> actuator;
    resetSimulationPose(m,d);resetSimulationCommands(m,d,actuator);mj_forward(m,d);
    const int64_t epoch=1'000'000'000;int tick=0;
    Packet damping{};for(auto& motor:damping.motor_cmd()) motor.kd()=3;
    double min_height=1,max_tilt=0;
    auto step=[&]() {
        actuator.apply(m,d,epoch+int64_t(tick)*1'000'000);mj_step(m,d);++tick;
        min_height=std::min(min_height,double(d->qpos[2]));max_tilt=std::max(max_tilt,tilt(d));
        for(int i=0;i<m->nu;++i) require(std::abs(d->actuator_force[i])<=std::max(std::abs(m->actuator_ctrlrange[2*i]),std::abs(m->actuator_ctrlrange[2*i+1]))+1e-6,"startup actuator limit");
    };
    // Match the operator's two waiting periods: no controller yet, then START
    // publishing damping while the operator reaches for the stand buttons.
    for(int i=0;i<10000;++i) step();
    for(int i=0;i<10000;++i) {
        if(i%2==0) actuator.receive(damping,epoch+int64_t(tick)*1'000'000);
        step();
    }
    require(min_height>.24&&max_tilt<.10,"fell before first posture command");
    std::cout<<"PASS 10 s disconnected + 10 s START damping: min_height="<<min_height<<" max_tilt_rad="<<max_tilt<<'\n';

    // Handoff to the same canonical stand target/gains used by HardPACT's
    // bridge. The shipped actuator/packet order is FR, FL, RR, RL (hip,
    // thigh, calf); actuator joint addresses resolve each configuration slot.
    Packet stand{};double start[12];
    for(int i=0;i<12;++i) start[i]=d->qpos[m->jnt_qposadr[m->actuator_trnid[2*i]]];
    for(int i=0;i<10000;++i) {
        for(int j=0;j<12;++j) {
            double target=j%3==0?(j/3%2==0?-.1:.1):j%3==1?.8:-1.5;
            auto& motor=stand.motor_cmd()[j];motor.q()=start[j]+std::min(1.,i*.001)*(target-start[j]);motor.kp()=60;motor.kd()=5;
        }
        actuator.receive(stand,epoch+int64_t(tick)*1'000'000);step();
    }
    require(d->qpos[2]>.29&&max_tilt<.15,"stand handoff unstable");
    std::cout<<"PASS 1 s stand interpolation + 9 s hold: height="<<d->qpos[2]<<" max_tilt_rad="<<max_tilt<<'\n';

    // Once handed off, STOP and stale transport must damp, never reactivate
    // local position holding. An armed packet immediately followed by STOP
    // before physics still counts as handoff (the callback owns that latch).
    auto check_damping=[&](int64_t now) {
        actuator.apply(m,d,now);
        for(int j=0;j<12;++j) {
            int joint=m->actuator_trnid[2*j];double expected=std::clamp(-3*d->qvel[m->jnt_dofadr[joint]],m->actuator_ctrlrange[2*j],m->actuator_ctrlrange[2*j+1]);
            require(std::abs(d->ctrl[j]-expected)<1e-9,"damping replaced by startup hold");
        }
    };
    const auto now=epoch+int64_t(tick)*1'000'000;
    actuator.receive(damping,now);check_damping(now);
    actuator.receive(stand,now);check_damping(now+100'000'001);
    resetSimulationPose(m,d);resetSimulationCommands(m,d,actuator);
    actuator.receive(stand,now);actuator.receive(damping,now);check_damping(now);
    std::cout<<"PASS STOP, stale command, superseded-command handoff\n";

    // A deliberate model reset starts a new supported episode. Pure-torque
    // controllers can also take over without providing position gains.
    resetSimulationPose(m,d);resetSimulationCommands(m,d,actuator);
    min_height=1;max_tilt=0;for(int i=0;i<10000;++i) step();
    require(min_height>.24&&max_tilt<.10,"reset did not restore supported home pose");
    Packet torque{};torque.motor_cmd()[0].tau()=1;
    actuator.receive(torque,now);actuator.apply(m,d,now);require(d->ctrl[0]==1,"pure-torque handoff failed");
    std::cout<<"PASS reset + 10 s wait and pure-torque handoff; no DDS initialized\n";
    mj_deleteData(d);mj_deleteModel(m);return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}

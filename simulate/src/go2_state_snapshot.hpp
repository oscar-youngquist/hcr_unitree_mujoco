#pragma once
#include <mujoco/mujoco.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <algorithm>
#include <cmath>

// Called only on the physics thread. Root truth sensors are intentionally not
// put in LowState: deployment estimates velocity from IMU/joints/foot forces.
// Sensor layout is that of the bundled Go2 scene: 12 q, 12 dq, 12 motor torques,
// quaternion WXYZ, body gyro and body proper acceleration. The caller retains
// other packet fields (e.g. remote input); this routine does not zero the message.
inline void fillGo2LowState(const mjModel* model,const mjData* data,unitree_go::msg::dds_::LowState_& state) {
    // Simulation tick is diagnostic milliseconds. The deployment watchdog uses
    // host packet-arrival time, never this potentially paused/reset clock.
    state.tick()=static_cast<uint32_t>(data->time*1000);
    for(int i=0;i<12;++i) {
        state.motor_state()[i].q()=data->sensordata[i];
        state.motor_state()[i].dq()=data->sensordata[i+12];
        state.motor_state()[i].tau_est()=data->sensordata[i+24];
    }
    for(int i=0;i<4;++i) state.imu_state().quaternion()[i]=data->sensordata[36+i];
    for(int i=0;i<3;++i) {
        state.imu_state().gyroscope()[i]=data->sensordata[40+i];
        state.imu_state().accelerometer()[i]=data->sensordata[43+i];
    }
    // Euler angles are compatibility diagnostics; control uses the quaternion.
    // Guard asin against float roundoff near +/- pi/2.
    const auto& q=state.imu_state().quaternion();
    state.imu_state().rpy()[0]=std::atan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]*q[1]+q[2]*q[2]));
    state.imu_state().rpy()[1]=std::asin(std::clamp(2*(q[0]*q[2]-q[3]*q[1]),-1.f,1.f));
    state.imu_state().rpy()[2]=std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
    // Sum positive contact-normal magnitudes in N into the Go2 foot-force
    // proxy. mj_contactForce returns contact-frame components; component zero
    // is normal force, not world Z. This scalar is KF contact evidence, not a
    // replacement for the policy's learned world-frame GRF or stance mask.
    const char* feet[]={"FR","FL","RR","RL"};
    double forces[4]={};
    int geoms[4];for(int f=0;f<4;++f) geoms[f]=mj_name2id(model,mjOBJ_GEOM,feet[f]);
    for(int c=0;c<data->ncon;++c) {
        mjtNum wrench[6];mj_contactForce(model,data,c,wrench);
        for(int f=0;f<4;++f) if(data->contact[c].geom[0]==geoms[f]||data->contact[c].geom[1]==geoms[f]) forces[f]+=std::max(0.,double(wrench[0]));
    }
    for(int f=0;f<4;++f) state.foot_force()[f]=static_cast<int16_t>(std::clamp(forces[f],0.,32767.));
}

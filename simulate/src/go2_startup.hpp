#pragma once
#include "actuator_bridge.hpp"

// Only the 12-motor Go2 with the supplied home keyframe opts into supported
// startup. Other robot models retain their existing reset/command behavior.
inline bool hasGo2Home(const mjModel* model) {
    return model->nu==12 && model->nq==19 && model->nv==18 &&
        mj_name2id(model,mjOBJ_JOINT,"FR_calf_joint")>=0 &&
        mj_name2id(model,mjOBJ_KEY,"home")>=0;
}
inline void resetSimulationPose(const mjModel* model,mjData* data) {
    if(hasGo2Home(model)) mj_resetDataKeyframe(model,data,mj_name2id(model,mjOBJ_KEY,"home"));
    else mj_resetData(model,data);
    // The legacy Go2 keyframe's ctrl values resemble joint positions, whereas
    // the XML actuators are torque motors. Do not apply those values as Nm.
    // ActuatorBridge computes physical PD+FF before the next physics step.
    mju_zero(data->ctrl,model->nu);
}
template<class Packet>
void resetSimulationCommands(const mjModel* model,const mjData* data,ActuatorBridge<Packet>& actuator) {
    actuator.reset();
    if(!hasGo2Home(model)) return;
    Packet hold{};
    for(int i=0;i<model->nu;++i) {
        const int joint=model->actuator_trnid[2*i];auto& motor=hold.motor_cmd()[i];
        motor.q()=data->qpos[model->jnt_qposadr[joint]];
        motor.dq()=0;motor.kp()=60;motor.kd()=3;motor.tau()=0;
    }
    // Real joint PD, with normal actuator limits and gravity/contact physics:
    // no root pinning, hidden support wrench, or overwrite of the live state.
    actuator.setStartupHold(hold);
}

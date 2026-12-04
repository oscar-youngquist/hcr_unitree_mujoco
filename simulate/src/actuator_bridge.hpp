#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

// DDS callback owns only the packet cache; the physics thread alone accesses
// mjData. The same adapter is used by the native headless mock-transport test.
// This adapter assumes the shipped Unitree hinge motor actuators, whose ctrl
// is torque in Nm (unit gear). It is not a general MuJoCo actuator/transmission
// conversion. Target positions/rates and gains retain Unitree physical units.
template<class Packet> class ActuatorBridge {
public:
    static int64_t nowNs() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    // Publish the entire packet and host arrival time as a single cache
    // generation; DDS threads never inspect qpos, qvel or sensordata.
    void receive(const Packet& packet,int64_t timestamp=nowNs()) {
        std::lock_guard<std::mutex> lock(mutex_);packet_=packet;received_=timestamp;
        // Before the first posture/torque/velocity command, the visual Go2 may
        // be held in its home pose while the operator starts the controller.
        // START initially publishes pure damping: it must not remove that
        // startup support before STAND arrives. Remember takeover even if a
        // later damping packet replaces this one before the next physics step.
        for(const auto& motor:packet.motor_cmd()) {
            if(motor.kp()>0 || (std::isfinite(motor.tau())&&motor.tau()!=0) ||
               (motor.kd()>0&&std::isfinite(motor.dq())&&motor.dq()!=0)) commanded_=true;
        }
    }
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        received_=0;packet_=Packet{};startup_hold_=false;commanded_=false;
    }
    // Explicit simulator initialization only. Never call this on a timeout or
    // STOP: after external control takes over, fallback remains damping until
    // an operator explicitly resets/reloads the simulation.
    void setStartupHold(const Packet& hold) {
        std::lock_guard<std::mutex> lock(mutex_);hold_=hold;startup_hold_=true;
    }
    // Physics-thread only, immediately BEFORE every mj_step. Held packets hold
    // targets/gains/FF, not total torque: PD must see this step's fresh q and qd.
    void apply(const mjModel* model,mjData* data,int64_t now=nowNs()) {
        Packet snapshot;int64_t received;bool hold;
        {std::lock_guard<std::mutex> lock(mutex_);
            hold=startup_hold_&&!commanded_;snapshot=hold?hold_:packet_;received=received_;}
        // Host monotonic time is intentional: paused/slowed simulation time
        // must not extend a command's 100 ms arrival timeout. Before the first
        // packet, after reset, or for a future stamp, use damping below unless
        // the visual simulator explicitly installed its initial home-pose hold.
        const bool fresh=hold||(received>0&&now>=received&&now-received<=100'000'000);
        // The cache lock is already released. All motors use one local packet
        // even if DDS receives another generation while this loop executes.
        for(int i=0;i<model->nu;++i) {
            // Motor actuators target hinge joints, matching all Unitree scenes.
            // Resolve addresses through the actuator's joint, not through
            // assumed qpos/qvel offsets or the previous sensor refresh.
            const int joint=model->actuator_trnid[2*i];
            const double q=data->qpos[model->jnt_qposadr[joint]],qd=data->qvel[model->jnt_dofadr[joint]];
            double torque=-3*qd;
            if(fresh&&i<static_cast<int>(snapshot.motor_cmd().size())) {
                const auto& motor=snapshot.motor_cmd()[i];
                // Unitree stop sentinels are irrelevant on a zero-gain branch.
                torque=motor.tau()+(motor.kp()==0?0:motor.kp()*(motor.q()-q))+
                    (motor.kd()==0?0:motor.kd()*(motor.dq()-qd));
            }
            if(!std::isfinite(torque)) torque=-3*qd;
            // Clamp the TOTAL PD+FF command, including damping fallback, using
            // this model's actuator control range. MuJoCo also enforces any
            // configured actuator force limits during the following step.
            if(model->actuator_ctrllimited[i]) torque=std::clamp(torque,model->actuator_ctrlrange[2*i],model->actuator_ctrlrange[2*i+1]);
            data->ctrl[i]=torque;
        }
    }
private:
    std::mutex mutex_;
    Packet packet_{};
    Packet hold_{};
    int64_t received_=0;
    bool startup_hold_=false,commanded_=false;
};

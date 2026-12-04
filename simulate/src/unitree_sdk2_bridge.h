#pragma once

#include <mujoco/mujoco.h>

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/dds_wrapper/robots/go2/go2.h>
#include <unitree/dds_wrapper/robots/g1/g1.h>

#include "param.h"
#include "actuator_bridge.hpp"
#include "go2_startup.hpp"
#include "go2_state_snapshot.hpp"
#include <type_traits>
#include "physics_joystick.h"

#define MOTOR_SENSOR_NUM 3

class UnitreeSDK2BridgeBase
{
public:
    UnitreeSDK2BridgeBase(mjModel *model, mjData *data)
    : mj_model_(model), mj_data_(data)
    {
        _check_sensor();
        if(param::config.print_scene_information == 1) {
            printSceneInformation();
        }
        if(param::config.use_joystick == 1) {
            if(param::config.joystick_type == "xbox") {
                joystick = std::make_shared<XBoxJoystick>(param::config.joystick_device, param::config.joystick_bits);
            } else if(param::config.joystick_type == "switch") {
                joystick  = std::make_shared<SwitchJoystick>(param::config.joystick_device, param::config.joystick_bits);
            } else if(param::config.joystick_type == "yahboom") {
                joystick  = std::make_shared<YahboomJoystick>(param::config.joystick_device, param::config.joystick_bits);
            } else if(param::config.joystick_type == "betop") {
                joystick  = std::make_shared<BeTopJoystick>(param::config.joystick_device, param::config.joystick_bits);
            } else {
                std::cerr << "Unsupported joystick type: " << param::config.joystick_type << std::endl;
                exit(EXIT_FAILURE);
            }
        }

    }

    // The physics thread owns derived bridges through this base pointer and
    // destroys/recreates them around model lifetimes, so destruction is virtual.
    virtual ~UnitreeSDK2BridgeBase() = default;
    virtual void applyCommand() = 0;
    virtual void resetCommands() = 0;
    virtual void run() = 0;

    void printSceneInformation()
    {
        auto printObjects = [this](const char* title, int count, int type, auto getIndex) {
            std::cout << "<<------------- " << title << " ------------->> " << std::endl;
            for (int i = 0; i < count; i++) {
                const char* name = mj_id2name(mj_model_, type, i);
                if (name) {
                    std::cout << title << "_index: " << getIndex(i) << ", " << "name: " << name;
                    if (type == mjOBJ_SENSOR) {
                        std::cout << ", dim: " << mj_model_->sensor_dim[i];
                    }
                    std::cout << std::endl;
                }
            }
            std::cout << std::endl;
        };
    
        printObjects("Link", mj_model_->nbody, mjOBJ_BODY, [](int i) { return i; });
        printObjects("Joint", mj_model_->njnt, mjOBJ_JOINT, [](int i) { return i; });
        printObjects("Actuator", mj_model_->nu, mjOBJ_ACTUATOR, [](int i) { return i; });
    
        int sensorIndex = 0;
        printObjects("Sensor", mj_model_->nsensor, mjOBJ_SENSOR, [&](int i) {
            int currentIndex = sensorIndex;
            sensorIndex += mj_model_->sensor_dim[i];
            return currentIndex;
        });
    }

protected:
    int num_motor_ = 0;
    int dim_motor_sensor_ = 0;

    mjData *mj_data_;
    mjModel *mj_model_;

    int have_imu_ = false;
    int have_frame_sensor_ = false;

    std::shared_ptr<unitree::common::UnitreeJoystick> joystick = nullptr;

    void _check_sensor()
    {
        num_motor_ = mj_model_->nu;
        dim_motor_sensor_ = MOTOR_SENSOR_NUM * num_motor_;
    
        for (int i = dim_motor_sensor_; i < mj_model_->nsensor; i++)
        {
            const char *name = mj_id2name(mj_model_, mjOBJ_SENSOR, i);
            if (strcmp(name, "imu_quat") == 0) {
                have_imu_ = true;
            }
            if (strcmp(name, "frame_pos") == 0) {
                have_frame_sensor_ = true;
            }
        }
    }
};

template <typename LowCmd_t, typename LowState_t>
class RobotBridge : public UnitreeSDK2BridgeBase
{
using HighState_t = unitree::robot::go2::publisher::SportModeState;
using WirelessController_t = unitree::robot::go2::publisher::WirelessController;

public:
    RobotBridge(mjModel *model, mjData *data) : UnitreeSDK2BridgeBase(model, data)
    {
        resetCommands();
        lowcmd = std::make_shared<LowCmd_t>("rt/lowcmd", [this](const void *msg){
            // Callback never reads/writes MuJoCo state.
            actuator_.receive(*static_cast<const typename LowCmd_t::MsgType*>(msg));
        });
        lowstate = std::make_unique<LowState_t>();
        lowstate->joystick = joystick;
        highstate = std::make_unique<HighState_t>();
        wireless_controller = std::make_unique<WirelessController_t>();
        wireless_controller->joystick = joystick;

    }

    // Stop callbacks before destroying their packet cache (reverse member
    // destruction order alone would destroy actuator_ before lowcmd).
    ~RobotBridge() override { lowcmd.reset(); }

    // Only the physics owner calls this; callbacks merely update actuator_'s
    // mutex-protected cache. Reuse the same packet across physics substeps.
    void applyCommand() override { actuator_.apply(mj_model_,mj_data_); }
    void resetCommands() override { resetSimulationCommands(mj_model_,mj_data_,actuator_); }

    // Called after mj_step on the physics thread, under the simulation mutex.
    // Publisher queues copy messages; no publisher thread sees live mjData.
    void run() override
    {
        if(!mj_data_) return;
        if(lowstate->joystick) { lowstate->joystick->update(); }

        // lowstate
        // Do not wait for the publisher: fill a complete outgoing snapshot
        // only when its buffer is available, then enqueue that copied message.
        if(lowstate->trylock()) {
            lowstate->msg_.tick() = static_cast<uint32_t>(mj_data_->time * 1000);
            for(int i(0); i<num_motor_; i++) {
                lowstate->msg_.motor_state()[i].q() = mj_data_->sensordata[i];
                lowstate->msg_.motor_state()[i].dq() = mj_data_->sensordata[i + num_motor_];
                lowstate->msg_.motor_state()[i].tau_est() = mj_data_->sensordata[i + 2 * num_motor_];
            }
            if(have_frame_sensor_) {
                lowstate->msg_.imu_state().quaternion()[0] = mj_data_->sensordata[dim_motor_sensor_ + 0];
                lowstate->msg_.imu_state().quaternion()[1] = mj_data_->sensordata[dim_motor_sensor_ + 1];
                lowstate->msg_.imu_state().quaternion()[2] = mj_data_->sensordata[dim_motor_sensor_ + 2];
                lowstate->msg_.imu_state().quaternion()[3] = mj_data_->sensordata[dim_motor_sensor_ + 3];

                double w = lowstate->msg_.imu_state().quaternion()[0];
                double x = lowstate->msg_.imu_state().quaternion()[1];
                double y = lowstate->msg_.imu_state().quaternion()[2];
                double z = lowstate->msg_.imu_state().quaternion()[3];

                lowstate->msg_.imu_state().rpy()[0] = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
                lowstate->msg_.imu_state().rpy()[1] = asin(2 * (w * y - z * x));
                lowstate->msg_.imu_state().rpy()[2] = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));

                lowstate->msg_.imu_state().gyroscope()[0] = mj_data_->sensordata[dim_motor_sensor_ + 4];
                lowstate->msg_.imu_state().gyroscope()[1] = mj_data_->sensordata[dim_motor_sensor_ + 5];
                lowstate->msg_.imu_state().gyroscope()[2] = mj_data_->sensordata[dim_motor_sensor_ + 6];

                lowstate->msg_.imu_state().accelerometer()[0] = mj_data_->sensordata[dim_motor_sensor_ + 7];
                lowstate->msg_.imu_state().accelerometer()[1] = mj_data_->sensordata[dim_motor_sensor_ + 8];
                lowstate->msg_.imu_state().accelerometer()[2] = mj_data_->sensordata[dim_motor_sensor_ + 9];
            }
            // Specialize only the Go2 layout/contact proxy. Keep other robot
            // message types on their existing generic sensor mapping.
            if constexpr(std::is_same_v<typename LowCmd_t::MsgType,unitree_go::msg::dds_::LowCmd_>)
                fillGo2LowState(mj_model_,mj_data_,lowstate->msg_);
            lowstate->unlockAndPublish();
        }
        // highstate
        if(have_frame_sensor_ && highstate->trylock()) {
            highstate->msg_.position()[0] = mj_data_->sensordata[dim_motor_sensor_ + 10];
            highstate->msg_.position()[1] = mj_data_->sensordata[dim_motor_sensor_ + 11];
            highstate->msg_.position()[2] = mj_data_->sensordata[dim_motor_sensor_ + 12];
            highstate->msg_.velocity()[0] = mj_data_->sensordata[dim_motor_sensor_ + 13];
            highstate->msg_.velocity()[1] = mj_data_->sensordata[dim_motor_sensor_ + 14];
            highstate->msg_.velocity()[2] = mj_data_->sensordata[dim_motor_sensor_ + 15];
            highstate->unlockAndPublish();
        }
        // wireless_controller
        if(wireless_controller->joystick) {
            wireless_controller->unlockAndPublish();
        }
    }

    std::unique_ptr<HighState_t> highstate;
    std::unique_ptr<WirelessController_t> wireless_controller;
    std::shared_ptr<LowCmd_t> lowcmd;
    std::unique_ptr<LowState_t> lowstate;
    
private:
    // Cache lifetime must exceed subscription callbacks; the destructor above
    // releases lowcmd first, before member destruction reaches this object.
    ActuatorBridge<typename LowCmd_t::MsgType> actuator_;
};


using Go2Bridge = RobotBridge<
    unitree::robot::SubscriptionBase<unitree_go::msg::dds_::LowCmd_>,
    unitree::robot::go2::publisher::LowState>;

using G1Bridge = RobotBridge<
    unitree::robot::SubscriptionBase<unitree_hg::msg::dds_::LowCmd_>,
    unitree::robot::g1::publisher::LowState>;

#include "ControllerConfiguration.hpp"
#include "BaseDriveSystem.hpp"

BaseDriveSystem::BaseDriveSystem(){
}

BaseDriveSystemInitStatus BaseDriveSystem::initialize(){
    for (int i{}; i<4; ++i) {
        WheelSpeedControllerInitStatus status = wheel_ctl_[i].initialize(BASE_DRIVE_CONFIG[i]);
        if (status != WheelSpeedControllerInitStatus::READY){
            return BaseDriveSystemInitStatus::FAILED;
        }
    }
    mode_ = BaseDriveSystemMode::ACTIVE;
    return BaseDriveSystemInitStatus::READY;
}

void BaseDriveSystem::execute() {
    // Pull latest commands from Pi
    serial_.execute();
    if (serial_.get_status() == SerialInterfaceStatus::VALID_MESSAGE){
        set_speed_commands(serial_.get_commands());
    }

    // Run the motor controllers
    std::array<WheelSpeedControllerMode,4> wheel_modes;
    for (int i{}; i<4; ++i) {
        wheel_ctl_[i].execute();
        wheel_modes[i] =  wheel_ctl_[i].get_mode();
    }

    // Handle modes
    // Current plan is to just force everything into the same mode for safety 
    if (mode_ == BaseDriveSystemMode::ACTIVE){
        for (int i{}; i<4; ++i) {
            if (wheel_modes[i] == WheelSpeedControllerMode::LOCKOUT) {
                for (int i{}; i<4; ++i) {
                    wheel_ctl_[i].lockout();
                }
                mode_ = BaseDriveSystemMode::LOCKOUT;
                return;
            }
        }
    } else if (mode_ == BaseDriveSystemMode::LOCKOUT){
        mode_ = BaseDriveSystemMode::ACTIVE;
        for (int i{}; i<4; ++i) {
            if (wheel_modes[i] != WheelSpeedControllerMode::ACTIVE) {
                mode_ = BaseDriveSystemMode::LOCKOUT; // wait for all wheels to recover
            }
        }
    }
}

void BaseDriveSystem::set_speed_commands(std::array<float, 4> wheel_cmds_radps){
   // Add nan check...
   
    for (int i{}; i<4 ++i){
        wheel_ctl_[i].set_speed_command(wheel_cmds_radps[i]);
    }
}

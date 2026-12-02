#include "ControllerConfiguration.hpp"
#include "BaseDriveSystem.hpp"
#include<cmath>

BaseDriveSystem::BaseDriveSystem(){
}

BaseDriveSystemInitStatus BaseDriveSystem::initialize(){
    serial_.initialize();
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
        const std::array<float, 4> cmd = serial_.get_commands();
        if (valid_command(cmd)){
            for (int i{}; i<4 ++i){
                wheel_speed_cmds_radps_ = cmd;
                wheel_ctl_[i].set_speed_command(wheel_speed_cmds_radps_[i]);
            }
        }
    }

    // Run the motor controllers
    std::array<WheelSpeedControllerMode,4> wheel_modes;
    for (int i{}; i<4; ++i) {
        wheel_ctl_[i].execute();
        wheel_modes_[i] =  wheel_ctl_[i].get_mode();
        wheel_speeds_radps_[i] = wheel_ctl_[i].get_wheel_speed();
    }

    // Handle modes
    if (mode_ == BaseDriveSystemMode::ACTIVE){
        for (int i{}; i<4; ++i) {
            if (wheel_modes[i] == WheelSpeedControllerMode::LOCKOUT) {
                for (int i{}; i<4; ++i) {
                    wheel_ctl_[i].lockout(); // Current plan is to just force everything into the same mode for safety 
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

bool BaseDriveSystem::valid_command(std::array<float, 4> &wheel_cmds_radps) const {
    bool valid = true;    
    for (int i{}; i<4 ++i){
        if (~std::isfinite(wheel_cmds_radps[i]){
            valid = false;
        }
    }
    if ((std::fabs(wheel_cmds_radps[0] - wheel_cmds_radps[2]) > EPS1) || 
        (std::fabs(wheel_cmds_radps[1] - wheel_cmds_radps[3]) > EPS1)){
        valid = false;
    }
    // Perhaps add a check for max difference in speeds on same axis
    return valid;
}

BaseDriveSystemTelemetry BaseDriveSystem::get_telemetry() const {
    BaseDriveSystemTelemetry telemetry = {
        .wheel_speeds_radps = wheel_speeds_radps_;
        .wheel_speed_cmds_radps = wheel_speed_cmds_radps_;
        .mode = mode_;
        .wheel_modes = wheel_modes_;
    };
    return telemetry
}

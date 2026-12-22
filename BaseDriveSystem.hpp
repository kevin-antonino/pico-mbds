#ifndef BASEDRIVESYSTEM_HPP
#define BASEDRIVESYSTEM_HPP
#include "WheelSpeedController.hpp"
#include "SerialInterface.hpp"

enum class BaseDriveSystemInitStatus{READY, FAILED};
enum class BaseDriveSystemMode{ACTIVE, INACTIVE, LOCKOUT};

typedef struct BaseDriveSystemTelemetry{
    std::array<float, 4> wheel_speeds_radps{};
    std::array<float, 4> wheel_speed_cmds_radps{};
    BaseDriveSystemMode mode{BaseDriveSystemMode::INACTIVE};
    std::array<WheelSpeedControllerMode, 4> wheel_modes;
} BaseDriveSystemTelemetry;

class BaseDriveSystem{
    public:
        BaseDriveSystem();
        BaseDriveSystemInitStatus initialize();
        void execute();
        BaseDriveSystemTelemetry get_telemetry() const;
    
    private:
        bool valid_command(const std::array<float, 4> &wheel_speed_cmds_radps) const;
        std::array<WheelSpeedController, 4> wheel_ctl_;
        BaseDriveSystemMode mode_;
        std::array<float, 4> wheel_speeds_radps_{};
        std::array<float, 4> wheel_speed_cmds_radps_{};
        std::array<WheelSpeedControllerMode, 4> wheel_modes_;
        static constexpr float EPS1 = 1.0e-2f;
        SerialInterface serial_;
};

#endif

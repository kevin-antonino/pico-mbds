#include "WheelSpeedController.hpp"
#include<array>

constexpr WheelSpeedControllerConfig front_left_config = {
    .pwm_pin = 27,
    .dir_pin = 26,
    .invert = true,
    .encoder_config = {
        .encoder_AB_pin = 2,
        .calibration_data = {0, 64, 128, 192},
        .invert = true
    }
};

constexpr WheelSpeedControllerConfig front_right_config = {
    .pwm_pin = 21,
    .dir_pin = 20,
    .invert = false,
    .encoder_config = {
        .encoder_AB_pin = 4,
        .calibration_data = {0, 64, 128, 192},
        .invert = false
    }
};

constexpr WheelSpeedControllerConfig rear_left_config = {
    .pwm_pin = 19,
    .dir_pin = 18,
    .invert = true,
    .encoder_config = {
        .encoder_AB_pin = 6,
        .calibration_data = {0, 64, 128, 192},
        .invert = true
    }
};

constexpr WheelSpeedControllerConfig rear_right_config = {
    .pwm_pin = 17,
    .dir_pin = 16,
    .invert = false,
    .encoder_config = {
        .encoder_AB_pin = 8,
        .calibration_data = {0, 64, 128, 192},
        .invert = false
    }
};

constexpr std::array<WheelSpeedControllerConfig, 4> BASE_DRIVE_CONFIG{front_left_config, front_right_config, rear_left_config, rear_right_config};

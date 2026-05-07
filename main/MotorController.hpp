#pragma once

#include <cstdint>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

class MotorController {
public:
    MotorController(gpio_num_t dir_pin, gpio_num_t brake_pin, ledc_channel_t pwm_channel, bool brake_enabled = true);

    esp_err_t begin();
    esp_err_t setSpeed(float pwm_value);

private:
    gpio_num_t dir_pin_;
    gpio_num_t brake_pin_;
    ledc_channel_t pwm_channel_;
    bool reverse_ = false;
    bool brake_ = false;
    bool brake_enabled_ = true;
};

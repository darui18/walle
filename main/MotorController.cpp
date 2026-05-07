#include "MotorController.hpp"

#include <algorithm>
#include <cmath>

#include "esp_check.h"

MotorController::MotorController(gpio_num_t dir_pin, gpio_num_t brake_pin, ledc_channel_t pwm_channel, bool brake_enabled)
    : dir_pin_(dir_pin), brake_pin_(brake_pin), pwm_channel_(pwm_channel), brake_enabled_(brake_enabled) {}

esp_err_t MotorController::begin() {
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << dir_pin_) | (1ULL << brake_pin_),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    // gpio_config：ESP-IDF 的 GPIO 批量配置 API，用来把方向/刹车引脚设置为输出模式。
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), "MotorController", "配置电机 GPIO 失败");
    // gpio_set_level：设置 GPIO 高/低电平；这里默认方向为正转。
    ESP_RETURN_ON_ERROR(gpio_set_level(dir_pin_, 1), "MotorController", "设置方向引脚失败");

    if (brake_enabled_) {
        ESP_RETURN_ON_ERROR(gpio_set_level(brake_pin_, 1), "MotorController", "启用刹车失败");
        brake_ = true;
    } else {
        ESP_RETURN_ON_ERROR(gpio_set_level(brake_pin_, 0), "MotorController", "关闭刹车失败");
        brake_ = false;
    }
    return ESP_OK;
}

esp_err_t MotorController::setSpeed(float pwm_value) {
    int duty = static_cast<int>(std::round(std::clamp(pwm_value, -255.0F, 255.0F)));

    if (duty > 0 && reverse_) {
        // gpio_set_level：切换 H 桥方向控制引脚，高电平表示正转。
        ESP_RETURN_ON_ERROR(gpio_set_level(dir_pin_, 1), "MotorController", "切换正转失败");
        reverse_ = false;
        if (brake_) {
            ESP_RETURN_ON_ERROR(gpio_set_level(brake_pin_, 0), "MotorController", "释放刹车失败");
            brake_ = false;
        }
    } else if (duty < 0 && !reverse_) {
        // gpio_set_level：低电平表示反转，具体方向取决于电机驱动板接线。
        ESP_RETURN_ON_ERROR(gpio_set_level(dir_pin_, 0), "MotorController", "切换反转失败");
        reverse_ = true;
        if (brake_) {
            ESP_RETURN_ON_ERROR(gpio_set_level(brake_pin_, 0), "MotorController", "释放刹车失败");
            brake_ = false;
        }
    } else if (brake_enabled_ && duty == 0 && !brake_) {
        ESP_RETURN_ON_ERROR(gpio_set_level(brake_pin_, 1), "MotorController", "启用刹车失败");
        brake_ = true;
    }

    const uint32_t ledc_duty = static_cast<uint32_t>(std::abs(duty));
    // ledc_set_duty：设置 ESP32 LEDC 硬件 PWM 的占空比，相当于 Arduino analogWrite 的职责。
    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, pwm_channel_, ledc_duty), "MotorController", "设置 PWM 占空比失败");
    // ledc_update_duty：把上面的占空比写入硬件，使 PWM 输出立即生效。
    return ledc_update_duty(LEDC_LOW_SPEED_MODE, pwm_channel_);
}

#include "Pca9685.hpp"

#include <cmath>

#include "esp_check.h"
#include "esp_rom_sys.h"

namespace {
constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t MODE2 = 0x01;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr uint8_t PRESCALE = 0xFE;
constexpr uint8_t MODE1_RESTART = 0x80;
constexpr uint8_t MODE1_SLEEP = 0x10;
constexpr uint8_t MODE1_AI = 0x20;
constexpr uint8_t MODE2_OUTDRV = 0x04;
constexpr uint16_t FULL_ON = 0x1000;
constexpr uint16_t FULL_OFF = 0x1000;
} // namespace

Pca9685::Pca9685(i2c_master_bus_handle_t bus, uint8_t address) : bus_(bus), address_(address) {}

esp_err_t Pca9685::begin() {
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address_,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {},
    };

    // i2c_master_bus_add_device：把 PCA9685 作为 I2C 从设备挂到总线上，并得到后续读写用的句柄。
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_, &dev_cfg, &device_), "PCA9685", "添加 I2C 设备失败");

    // write8：通过 ESP-IDF I2C API 写寄存器，复位 PCA9685 并开启自动地址递增。
    ESP_RETURN_ON_ERROR(write8(MODE1, MODE1_AI), "PCA9685", "初始化 MODE1 失败");
    ESP_RETURN_ON_ERROR(write8(MODE2, MODE2_OUTDRV), "PCA9685", "初始化 MODE2 失败");
    return ESP_OK;
}

esp_err_t Pca9685::setPwmFrequency(float frequency_hz) {
    const float prescale_value = 25000000.0F / (4096.0F * frequency_hz) - 1.0F;
    const auto prescale = static_cast<uint8_t>(std::floor(prescale_value + 0.5F));

    uint8_t old_mode = 0;
    ESP_RETURN_ON_ERROR(read8(MODE1, old_mode), "PCA9685", "读取 MODE1 失败");
    const uint8_t sleep_mode = (old_mode & ~MODE1_RESTART) | MODE1_SLEEP;

    // 按 PCA9685 手册要求，改 PWM 频率前先进入 sleep，再写 PRESCALE，最后唤醒并重启。
    ESP_RETURN_ON_ERROR(write8(MODE1, sleep_mode), "PCA9685", "进入 sleep 模式失败");
    ESP_RETURN_ON_ERROR(write8(PRESCALE, prescale), "PCA9685", "写预分频失败");
    ESP_RETURN_ON_ERROR(write8(MODE1, old_mode | MODE1_AI), "PCA9685", "退出 sleep 模式失败");
    esp_rom_delay_us(5000);
    return write8(MODE1, (old_mode | MODE1_AI | MODE1_RESTART) & ~MODE1_SLEEP);
}

esp_err_t Pca9685::setPwm(uint8_t channel, uint16_t on_tick, uint16_t off_tick) {
    const uint8_t reg = LED0_ON_L + 4 * channel;
    const uint8_t payload[] = {
        reg,
        static_cast<uint8_t>(on_tick & 0xFF),
        static_cast<uint8_t>(on_tick >> 8),
        static_cast<uint8_t>(off_tick & 0xFF),
        static_cast<uint8_t>(off_tick >> 8),
    };

    // i2c_master_transmit：一次发送寄存器地址和 4 个 PWM 字节，设置某一路舵机的开/关计数点。
    return i2c_master_transmit(device_, payload, sizeof(payload), -1);
}

esp_err_t Pca9685::setPin(uint8_t channel, uint16_t value, bool invert) {
    value = std::min<uint16_t>(value, 4095);
    if (invert) {
        if (value == 0) return setPwm(channel, FULL_ON, 0);
        if (value == 4095) return setPwm(channel, 0, FULL_OFF);
        return setPwm(channel, 0, 4095 - value);
    }

    if (value == 4095) return setPwm(channel, FULL_ON, 0);
    if (value == 0) return setPwm(channel, 0, FULL_OFF);
    return setPwm(channel, 0, value);
}

esp_err_t Pca9685::write8(uint8_t reg, uint8_t value) {
    const uint8_t payload[] = {reg, value};
    // i2c_master_transmit：ESP-IDF 主机发送函数，这里用于写 PCA9685 单个寄存器。
    return i2c_master_transmit(device_, payload, sizeof(payload), -1);
}

esp_err_t Pca9685::read8(uint8_t reg, uint8_t &value) {
    // i2c_master_transmit_receive：先发送寄存器地址，再读取返回值，适合 I2C 寄存器型设备。
    return i2c_master_transmit_receive(device_, &reg, 1, &value, 1, -1);
}

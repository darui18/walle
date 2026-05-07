#pragma once

#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"

class Pca9685 {
public:
    Pca9685(i2c_master_bus_handle_t bus, uint8_t address);

    esp_err_t begin();
    esp_err_t setPwmFrequency(float frequency_hz);
    esp_err_t setPwm(uint8_t channel, uint16_t on_tick, uint16_t off_tick);
    esp_err_t setPin(uint8_t channel, uint16_t value, bool invert = false);

private:
    esp_err_t write8(uint8_t reg, uint8_t value);
    esp_err_t read8(uint8_t reg, uint8_t &value);

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t device_ = nullptr;
    uint8_t address_ = 0;
};

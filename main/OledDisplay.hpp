#pragma once

#include <array>
#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"

class OledDisplay {
public:
    OledDisplay(i2c_master_bus_handle_t bus, uint8_t address);

    esp_err_t begin();
    esp_err_t displayLevel(int battery_percent);

private:
    esp_err_t command(uint8_t cmd);
    esp_err_t data(const uint8_t *bytes, size_t len);
    void clear();
    void drawPixel(int x, int y);
    void drawBox(int x, int y, int w, int h);
    void drawLine(int x0, int y0, int x1, int y1);
    void drawDisc(int cx, int cy, int r);
    void drawSun();
    esp_err_t flush();

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t device_ = nullptr;
    uint8_t address_ = 0;
    std::array<uint8_t, 128 * 64 / 8> buffer_{};
};

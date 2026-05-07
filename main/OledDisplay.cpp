#include "OledDisplay.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "esp_check.h"
#include "esp_rom_sys.h"

OledDisplay::OledDisplay(i2c_master_bus_handle_t bus, uint8_t address) : bus_(bus), address_(address) {}

esp_err_t OledDisplay::begin() {
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address_,
        .scl_speed_hz = 400000,
        .scl_wait_us = 0,
        .flags = {},
    };

    // i2c_master_bus_add_device：把 SSD1306 OLED 加入同一条 I2C 总线，后面用 device_ 发送命令/显存。
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_, &dev_cfg, &device_), "OLED", "添加 OLED I2C 设备失败");

    const uint8_t init_cmds[] = {
        0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40, 0x81, 0x7F, 0xA1, 0xA6,
        0xA8, 0x3F, 0xA4, 0xD3, 0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF,
    };
    for (uint8_t cmd : init_cmds) {
        ESP_RETURN_ON_ERROR(command(cmd), "OLED", "发送初始化命令失败");
    }
    clear();
    return flush();
}

esp_err_t OledDisplay::displayLevel(int battery_percent) {
    clear();
    drawSun();

    drawBox(108, 0, 16, 40);
    if (battery_percent > 55) drawBox(96, 0, 7, 40);
    if (battery_percent > 60) drawBox(84, 0, 7, 40);
    if (battery_percent > 65) drawBox(72, 0, 7, 40);
    if (battery_percent > 70) drawBox(60, 0, 7, 40);
    if (battery_percent > 75) drawBox(48, 0, 7, 40);
    if (battery_percent > 80) drawBox(36, 0, 7, 40);
    if (battery_percent > 85) drawBox(24, 0, 7, 40);
    if (battery_percent > 90) drawBox(12, 0, 7, 40);
    if (battery_percent > 95) drawBox(0, 0, 7, 40);

    return flush();
}

esp_err_t OledDisplay::command(uint8_t cmd) {
    const uint8_t payload[] = {0x00, cmd};
    // i2c_master_transmit：控制字节 0x00 表示后面是 OLED 命令，不是显示数据。
    return i2c_master_transmit(device_, payload, sizeof(payload), -1);
}

esp_err_t OledDisplay::data(const uint8_t *bytes, size_t len) {
    std::vector<uint8_t> payload(len + 1);
    payload[0] = 0x40;
    std::memcpy(payload.data() + 1, bytes, len);
    // i2c_master_transmit：控制字节 0x40 表示后面是 OLED 显存数据。
    return i2c_master_transmit(device_, payload.data(), payload.size(), -1);
}

void OledDisplay::clear() {
    buffer_.fill(0);
}

void OledDisplay::drawPixel(int x, int y) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    buffer_[x + (y / 8) * 128] |= static_cast<uint8_t>(1U << (y & 7));
}

void OledDisplay::drawBox(int x, int y, int w, int h) {
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) drawPixel(xx, yy);
    }
}

void OledDisplay::drawLine(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (true) {
        drawPixel(x0, y0);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void OledDisplay::drawDisc(int cx, int cy, int r) {
    for (int y = -r; y <= r; ++y) {
        for (int x = -r; x <= r; ++x) {
            if (x * x + y * y <= r * r) drawPixel(cx + x, cy + y);
        }
    }
}

void OledDisplay::drawSun() {
    drawDisc(20, 55, 3);
    drawLine(20, 50, 20, 46);
    drawLine(20, 60, 20, 63);
    drawLine(15, 55, 11, 55);
    drawLine(25, 55, 29, 55);
    drawLine(22, 54, 25, 47);
    drawLine(25, 53, 29, 50);
    drawLine(16, 53, 12, 50);
    drawLine(18, 51, 16, 47);
    drawLine(16, 58, 12, 60);
    drawLine(18, 60, 16, 63);
    drawLine(25, 58, 29, 60);
    drawLine(22, 60, 25, 63);
}

esp_err_t OledDisplay::flush() {
    for (uint8_t page = 0; page < 8; ++page) {
        ESP_RETURN_ON_ERROR(command(static_cast<uint8_t>(0xB0 + page)), "OLED", "设置页地址失败");
        ESP_RETURN_ON_ERROR(command(0x00), "OLED", "设置列低位失败");
        ESP_RETURN_ON_ERROR(command(0x10), "OLED", "设置列高位失败");
        ESP_RETURN_ON_ERROR(data(buffer_.data() + page * 128, 128), "OLED", "刷新显存失败");
    }
    return ESP_OK;
}

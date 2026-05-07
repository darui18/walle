#include <cstdio>

#include "Pca9685.hpp"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr char TAG[] = "walle_calibration";
constexpr gpio_num_t PIN_SERVO_ENABLE = GPIO_NUM_7;
constexpr gpio_num_t PIN_I2C_SDA = GPIO_NUM_21;
constexpr gpio_num_t PIN_I2C_SCL = GPIO_NUM_22;
constexpr i2c_port_num_t I2C_PORT = I2C_NUM_0;
constexpr uint8_t PCA9685_I2C_ADDR = 0x40;
constexpr int SERVOS = 7;

Pca9685 *pwm = nullptr;
int preset[][2] = {{398, 112}, {565, 188}, {200, 400}, {475, 230}, {270, 440}, {350, 185}, {188, 360}};
float restpos[7] = {50, 50, 40, 0, 0, 100, 100};
const char *messages1[7] = {"Head Rotation - ", "Neck Top Joint - ", "Neck Bottom Joint - ", "Eye Right - ", "Eye Left - ", "Arm Left - ", "Arm Right - "};
const char *messages2[][2] = {{"LOW (head facing left)", "HIGH (head facing right)"}, {"LOW (head looking up)", "HIGH (head looking down)"}, {"LOW (head looking down)", "HIGH (head looking up)"}, {"LOW (eye rotated down)", "HIGH (eye rotated up)"}, {"LOW (eye rotated down)", "HIGH (eye rotated up)"}, {"LOW (arm rotated down)", "HIGH (arm rotated up)"}, {"LOW (arm rotated down)", "HIGH (arm rotated up)"}};
int currentServo = 0;
int currentPosition = -1;
int position = preset[0][0] - 1;

int64_t millis() { return esp_timer_get_time() / 1000; }
void delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

esp_err_t initHardware(i2c_master_bus_handle_t *bus) {
    const gpio_config_t servo_enable_conf = {
        .pin_bit_mask = 1ULL << PIN_SERVO_ENABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    // gpio_config：把 PCA9685 OE 使能脚配置为输出，校准时可整体打开/关闭舵机输出。
    ESP_RETURN_ON_ERROR(gpio_config(&servo_enable_conf), TAG, "配置 GPIO 失败");
    ESP_RETURN_ON_ERROR(gpio_set_level(PIN_SERVO_ENABLE, 1), TAG, "关闭舵机输出失败");

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {.enable_internal_pullup = true},
    };
    // i2c_new_master_bus：创建 I2C 主机总线，PCA9685 舵机板会挂在这条总线上。
    return i2c_new_master_bus(&bus_cfg, bus);
}

void changeServoPosition(int newPosition) {
    while (position != newPosition) {
        position += (position < newPosition) ? 1 : -1;
        pwm->setPwm(currentServo, 0, position);
        delay_ms(5);
    }
}

void softStart() {
    int64_t endTime = millis() + 1000;
    while (endTime > millis()) {
        pwm->setPwm(currentServo, 0, position);
        delay_ms(10);
        pwm->setPin(currentServo, 0);
        delay_ms(50);
    }
    pwm->setPwm(currentServo, 0, position);
}

void outputResults() {
    printf("Calibrated values - please copy these into main/walle_main.cpp:\n\n");
    printf("int preset[][2] =  {{%d,%d},  // head rotation\n", preset[0][0], preset[0][1]);
    printf("                    {%d,%d},  // neck top\n", preset[1][0], preset[1][1]);
    printf("                    {%d,%d},  // neck bottom\n", preset[2][0], preset[2][1]);
    printf("                    {%d,%d},  // eye right\n", preset[3][0], preset[3][1]);
    printf("                    {%d,%d},  // eye left\n", preset[4][0], preset[4][1]);
    printf("                    {%d,%d},  // arm left\n", preset[5][0], preset[5][1]);
    printf("                    {%d,%d}}}; // arm right\n", preset[6][0], preset[6][1]);
    while (true) delay_ms(1000);
}

void moveToNextPosition() {
    if (currentPosition != -1) {
        preset[currentServo][currentPosition] = position;
        printf("[Confirmed Position: %d]\n\n", position);
    }

    if (currentPosition < 1) {
        currentPosition++;
    } else {
        changeServoPosition(int(restpos[currentServo] / 100.0F * (preset[currentServo][1] - preset[currentServo][0]) + preset[currentServo][0]));
        pwm->setPin(currentServo, 0);
        currentServo++;
        if (currentServo == SERVOS) {
            gpio_set_level(PIN_SERVO_ENABLE, 1);
            outputResults();
        }
        currentPosition = 0;
        position = preset[currentServo][currentPosition] - 1;
        softStart();
    }

    printf("%s%s\n", messages1[currentServo], messages2[currentServo][currentPosition]);
    printf("-----------------------------------\n");
    printf("Commands: 'a'=-10, 'd'=+10, 'z'=-1, 'c'=+1, 'n'=confirm\n");
    changeServoPosition(preset[currentServo][currentPosition]);
}

void readCommand(char inchar) {
    if (inchar == 'n') moveToNextPosition();
    else if (inchar == 'a') changeServoPosition(position - 10);
    else if (inchar == 'd') changeServoPosition(position + 10);
    else if (inchar == 'z') changeServoPosition(position - 1);
    else if (inchar == 'c') changeServoPosition(position + 1);
}
} // namespace

extern "C" void app_main(void) {
    i2c_master_bus_handle_t bus = nullptr;
    ESP_ERROR_CHECK(initHardware(&bus));
    Pca9685 pca(bus, PCA9685_I2C_ADDR);
    pwm = &pca;
    ESP_ERROR_CHECK(pwm->begin());
    ESP_ERROR_CHECK(pwm->setPwmFrequency(60));
    for (int i = 0; i < SERVOS; i++) pwm->setPin(i, 0);

    printf("////////// Starting Wall-E ESP-IDF Calibration Program //////////\n");
    gpio_set_level(PIN_SERVO_ENABLE, 0);
    softStart();
    moveToNextPosition();

    while (true) {
        int c = getchar();
        if (c != EOF) readCommand(static_cast<char>(c));
        delay_ms(10);
    }
}

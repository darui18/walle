#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/adc.h"
#include "driver/ledc.h"
#include "driver/uart.h"

// ESP32 引脚映射：如需适配你的接线，只改这里即可。
static constexpr gpio_num_t PIN_DIRECTION_L = GPIO_NUM_12;   // 左履带方向控制 GPIO
static constexpr gpio_num_t PIN_DIRECTION_R = GPIO_NUM_13;   // 右履带方向控制 GPIO
static constexpr gpio_num_t PIN_BRAKE_L = GPIO_NUM_9;        // 左履带刹车 GPIO
static constexpr gpio_num_t PIN_BRAKE_R = GPIO_NUM_8;        // 右履带刹车 GPIO
static constexpr gpio_num_t PIN_PWM_SPEED_L = GPIO_NUM_10;    // 左履带 PWM 调速 GPIO
static constexpr gpio_num_t PIN_PWM_SPEED_R = GPIO_NUM_11;    // 右履带 PWM 调速 GPIO
static constexpr gpio_num_t PIN_SERVO_ENABLE = GPIO_NUM_7;   // PCA9685 OE，低电平使能舵机输出
static constexpr gpio_num_t PIN_BUZZER = GPIO_NUM_4;         // 蜂鸣器 GPIO
static constexpr gpio_num_t PIN_UART_RX = GPIO_NUM_2;        // 外部串口 RX
static constexpr gpio_num_t PIN_UART_TX = GPIO_NUM_3;        // 外部串口 TX
static constexpr gpio_num_t PIN_I2C_SDA = GPIO_NUM_21;       // I2C SDA，连接 PCA9685/OLED
static constexpr gpio_num_t PIN_I2C_SCL = GPIO_NUM_22;       // I2C SCL，连接 PCA9685/OLED

static constexpr adc1_channel_t BATTERY_ADC_CHANNEL = ADC1_CHANNEL_2; // ESP32 GPIO34/A2 等效电池采样通道

static constexpr ledc_channel_t MOTOR_L_LEDC_CHANNEL = LEDC_CHANNEL_0;
static constexpr ledc_channel_t MOTOR_R_LEDC_CHANNEL = LEDC_CHANNEL_1;
static constexpr ledc_channel_t BUZZER_LEDC_CHANNEL = LEDC_CHANNEL_2;
static constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
static constexpr ledc_timer_t BUZZER_LEDC_TIMER = LEDC_TIMER_1;

static constexpr i2c_port_num_t I2C_PORT = I2C_NUM_0;
static constexpr uint8_t PCA9685_I2C_ADDR = 0x40;
static constexpr uint8_t OLED_I2C_ADDR = 0x3C;

static constexpr bool ENABLE_BATTERY_LEVEL = true;
static constexpr bool ENABLE_OLED = true;
static constexpr float BATTERY_MAX_VOLTAGE = 12.6F;
static constexpr float BATTERY_MIN_VOLTAGE = 10.2F;
static constexpr float DIVIDER_SCALING_FACTOR = 0.3197F;

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "MotorController.hpp"
#include "OledDisplay.hpp"
#include "Pca9685.hpp"
#include "Queue.hpp"
#include "animations.hpp"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "walle_config.hpp"
#include "walle_types.hpp"

namespace {
constexpr char TAG[] = "walle";
constexpr int SERVO_UPDATE_TIME_MS = 10;
constexpr int SERVO_OFF_TIME_MS = 6000;
constexpr int STATUS_CHECK_TIME_MS = 10000;
constexpr int CONTROLLER_THRESHOLD = 1;
constexpr int MAX_SERIAL_LENGTH = 5;
constexpr int QUEUE_LENGTH = 40;
constexpr uart_port_t COMMAND_UART = UART_NUM_1;
constexpr int UART_BUFFER_SIZE = 256;

int preset[][2] = {{478, 262}, {195, 518}, {290, 570}, {360, 250}, {390, 450}, {470, 185}, {128, 380}};
float curpos[] = {248, 560, 140, 475, 270, 250, 290, 180, 180};
float setpos[] = {248, 560, 140, 475, 270, 250, 290, 0, 0};
float curvel[] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
float maxvel[] = {500, 400, 500, 2400, 2400, 600, 600, 255, 255};
float accell[] = {350, 300, 480, 1800, 1800, 500, 500, 800, 800};

animation_t animation_buffer[QUEUE_LENGTH];
Queue<animation_t> queue(QUEUE_LENGTH, animation_buffer);

i2c_master_bus_handle_t i2c_bus = nullptr;
Pca9685 pwm(i2c_bus, PCA9685_I2C_ADDR);
OledDisplay oled(i2c_bus, OLED_I2C_ADDR);
MotorController motor_l(PIN_DIRECTION_L, PIN_BRAKE_L, MOTOR_L_LEDC_CHANNEL, false);
MotorController motor_r(PIN_DIRECTION_R, PIN_BRAKE_R, MOTOR_R_LEDC_CHANNEL, false);

int pwmspeed = 255;
int moveValue = 0;
int turnValue = 0;
int turnOffset = 0;
int motorDeadzone = 0;
int64_t lastTimeUs = 0;
int64_t animeTimerMs = 0;
int64_t motorTimerMs = 0;
int64_t statusTimerMs = 0;
int64_t updateTimerMs = 0;
bool autoMode = false;
char firstChar = 0;
char serialBuffer[MAX_SERIAL_LENGTH] = {};
uint8_t serialLength = 0;

int64_t millis() { return esp_timer_get_time() / 1000; }
int64_t micros() { return esp_timer_get_time(); }
void delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

esp_err_t initGpio() {
    const gpio_config_t servo_enable_conf = {
        .pin_bit_mask = 1ULL << PIN_SERVO_ENABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    // gpio_config：把 PCA9685 输出使能脚配置成输出，后面用 gpio_set_level 控制舵机供能。
    ESP_RETURN_ON_ERROR(gpio_config(&servo_enable_conf), TAG, "配置舵机使能 GPIO 失败");
    return gpio_set_level(PIN_SERVO_ENABLE, 1);
}

esp_err_t initBuzzerTimer(uint32_t frequency_hz);

esp_err_t initI2c() {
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
    // i2c_new_master_bus：ESP-IDF 新版 I2C 主机初始化 API，创建可挂多个 I2C 设备的总线句柄。
    return i2c_new_master_bus(&bus_cfg, &i2c_bus);
}

esp_err_t initLedc() {
    const ledc_timer_config_t motor_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = MOTOR_LEDC_TIMER,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };
    // ledc_timer_config：配置 LEDC PWM 定时器，电机使用 8 bit 占空比以兼容原 analogWrite 0-255。
    ESP_RETURN_ON_ERROR(ledc_timer_config(&motor_timer), TAG, "配置电机 PWM 定时器失败");

    ESP_RETURN_ON_ERROR(initBuzzerTimer(1000), TAG, "配置蜂鸣器 PWM 定时器失败");

    const ledc_channel_config_t channels[] = {
        {.gpio_num = PIN_PWM_SPEED_L, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = MOTOR_L_LEDC_CHANNEL, .intr_type = LEDC_INTR_DISABLE, .timer_sel = MOTOR_LEDC_TIMER, .duty = 0, .hpoint = 0, .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD, .flags = {}},
        {.gpio_num = PIN_PWM_SPEED_R, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = MOTOR_R_LEDC_CHANNEL, .intr_type = LEDC_INTR_DISABLE, .timer_sel = MOTOR_LEDC_TIMER, .duty = 0, .hpoint = 0, .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD, .flags = {}},
        {.gpio_num = PIN_BUZZER, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = BUZZER_LEDC_CHANNEL, .intr_type = LEDC_INTR_DISABLE, .timer_sel = BUZZER_LEDC_TIMER, .duty = 0, .hpoint = 0, .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD, .flags = {}},
    };

    for (const auto &channel : channels) {
        // ledc_channel_config：把某个 GPIO 绑定到 LEDC 通道，之后可输出电机或蜂鸣器 PWM。
        ESP_RETURN_ON_ERROR(ledc_channel_config(&channel), TAG, "配置 LEDC 通道失败");
    }
    return ESP_OK;
}

esp_err_t initBuzzerTimer(uint32_t frequency_hz) {
    const ledc_timer_config_t buzzer_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = BUZZER_LEDC_TIMER,
        .freq_hz = frequency_hz,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };
    return ledc_timer_config(&buzzer_timer);
}

void tone(uint32_t frequency_hz) {
    ESP_ERROR_CHECK(initBuzzerTimer(frequency_hz));
    // ledc_set_duty/ledc_update_duty：用 50% 左右占空比输出方波，实现 Arduino tone 的蜂鸣效果。
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, BUZZER_LEDC_CHANNEL, 512));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, BUZZER_LEDC_CHANNEL));
}

void noTone() {
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, BUZZER_LEDC_CHANNEL, 0));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, BUZZER_LEDC_CHANNEL));
}

esp_err_t initUart() {
    const uart_config_t uart_config = {
        .baud_rate = 57600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };
    // uart_driver_install：安装 UART 驱动并创建接收缓冲区，用于替代 Arduino SoftwareSerial。
    ESP_RETURN_ON_ERROR(uart_driver_install(COMMAND_UART, UART_BUFFER_SIZE, 0, 0, nullptr, 0), TAG, "安装 UART 驱动失败");
    // uart_param_config：设置波特率、数据位、校验位、停止位等串口参数。
    ESP_RETURN_ON_ERROR(uart_param_config(COMMAND_UART, &uart_config), TAG, "配置 UART 参数失败");
    // uart_set_pin：把 UART 功能映射到指定 GPIO，ESP32 引脚矩阵支持灵活换脚。
    return uart_set_pin(COMMAND_UART, PIN_UART_TX, PIN_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void readSerialByte(uint8_t inchar);
void evaluateSerial();

void pollSerial() {
    uint8_t byte = 0;
    // uart_read_bytes：从 UART 驱动缓冲区读取数据；timeout=0 表示非阻塞轮询。
    while (uart_read_bytes(COMMAND_UART, &byte, 1, 0) == 1) readSerialByte(byte);
    // getchar：读取 USB/监视器标准输入，便于用 idf.py monitor 直接调试命令。
    int c = getchar();
    if (c != EOF) readSerialByte(static_cast<uint8_t>(c));
}

void readSerialByte(uint8_t inchar) {
    if (inchar == '\n' || inchar == '\r') {
        if (serialLength > 0) evaluateSerial();
        serialBuffer[0] = 0;
        serialLength = 0;
    } else {
        if (serialLength == 0) firstChar = static_cast<char>(inchar);
        else {
            serialBuffer[serialLength - 1] = static_cast<char>(inchar);
            serialBuffer[serialLength] = 0;
        }
        serialLength++;
        if (serialLength == MAX_SERIAL_LENGTH) {
            evaluateSerial();
            serialBuffer[0] = 0;
            serialLength = 0;
        }
    }
}

void evaluateSerial() {
    const int number = std::atoi(serialBuffer);
    ESP_LOGI(TAG, "Command %c%d", firstChar, number);

    if (firstChar == 'X' && number >= -100 && number <= 100) turnValue = int(number * 2.55F);
    else if (firstChar == 'Y' && number >= -100 && number <= 100) moveValue = int(number * 2.55F);
    else if (firstChar == 'S' && number >= -100 && number <= 100) turnOffset = number;
    else if (firstChar == 'O' && number >= 0 && number <= 250) motorDeadzone = number;
    else if (firstChar == 'A') playAnimation(number, queue);
    else if (firstChar == 'M' && number == 0) autoMode = false;
    else if (firstChar == 'M' && number == 1) autoMode = true;
    else if (firstChar == 'L' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[5] = int(number * 0.01F * (preset[5][1] - preset[5][0]) + preset[5][0]); }
    else if (firstChar == 'R' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[6] = int(number * 0.01F * (preset[6][1] - preset[6][0]) + preset[6][0]); }
    else if (firstChar == 'B' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[2] = int(number * 0.01F * (preset[2][1] - preset[2][0]) + preset[2][0]); }
    else if (firstChar == 'T' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[1] = int(number * 0.01F * (preset[1][1] - preset[1][0]) + preset[1][0]); }
    else if (firstChar == 'G' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[0] = int(number * 0.01F * (preset[0][1] - preset[0][0]) + preset[0][0]); }
    else if (firstChar == 'E' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[4] = int(number * 0.01F * (preset[4][1] - preset[4][0]) + preset[4][0]); }
    else if (firstChar == 'U' && number >= 0 && number <= 100) { autoMode = false; queue.clear(); setpos[3] = int(number * 0.01F * (preset[3][1] - preset[3][0]) + preset[3][0]); }
    else if (firstChar == 'w') { moveValue = pwmspeed; turnValue = 0; setpos[0] = (preset[0][1] + preset[0][0]) / 2; }
    else if (firstChar == 'q') { moveValue = 0; turnValue = 0; setpos[0] = (preset[0][1] + preset[0][0]) / 2; }
    else if (firstChar == 's') { moveValue = -pwmspeed; turnValue = 0; setpos[0] = (preset[0][1] + preset[0][0]) / 2; }
    else if (firstChar == 'a') { moveValue = 0; turnValue = -pwmspeed; setpos[0] = preset[0][0]; }
    else if (firstChar == 'd') { moveValue = 0; turnValue = pwmspeed; setpos[0] = preset[0][1]; }
    else if (firstChar == 'j') { setpos[4] = preset[4][0]; setpos[3] = preset[3][1]; }
    else if (firstChar == 'l') { setpos[4] = preset[4][1]; setpos[3] = preset[3][0]; }
    else if (firstChar == 'i') { setpos[4] = preset[4][0]; setpos[3] = preset[3][0]; }
    else if (firstChar == 'k') { setpos[4] = int(0.4F * (preset[4][1] - preset[4][0]) + preset[4][0]); setpos[3] = int(0.4F * (preset[3][1] - preset[3][0]) + preset[3][0]); }
    else if (firstChar == 'f') { setpos[1] = preset[1][0]; setpos[2] = (preset[2][1] + preset[2][0]) / 2; }
    else if (firstChar == 'g') { setpos[1] = preset[1][1]; setpos[2] = preset[2][0]; }
    else if (firstChar == 'h') { setpos[1] = preset[1][0]; setpos[2] = preset[2][0]; }
    else if (firstChar == 'b') { setpos[5] = preset[5][0]; setpos[6] = preset[6][1]; }
    else if (firstChar == 'n') { setpos[5] = (preset[5][0] + preset[5][1]) / 2; setpos[6] = (preset[6][0] + preset[6][1]) / 2; }
    else if (firstChar == 'm') { setpos[5] = preset[5][1]; setpos[6] = preset[6][0]; }
}

uint32_t randomRange(uint32_t min_value, uint32_t max_value) {
    if (max_value <= min_value) return min_value;
    // esp_random：ESP-IDF 随机数 API，用硬件 RNG 产生自动动作的随机目标。
    return min_value + (esp_random() % (max_value - min_value));
}

void manageAnimations() {
    if ((queue.size() > 0) && (animeTimerMs <= millis())) {
        animation_t current = queue.pop();
        animeTimerMs = millis() + current.timer;
        for (int i = 0; i < NUMBER_OF_SERVOS; i++) {
            if (current.servos[i] >= 0) setpos[i] = int(current.servos[i] * 0.01F * (preset[i][1] - preset[i][0]) + preset[i][0]);
        }
    } else if (autoMode && queue.empty() && (animeTimerMs <= millis())) {
        for (int i = 0; i < NUMBER_OF_SERVOS; i++) {
            if (randomRange(0, 2) == 1) {
                if (i == 0 || i == 1 || i == 5 || i == 6) {
                    unsigned int min_pos = preset[i][0];
                    unsigned int max_pos = preset[i][1];
                    if (min_pos > max_pos) std::swap(min_pos, max_pos);
                    setpos[i] = randomRange(min_pos, max_pos + 1);
                } else if (i == 3) {
                    int midPos1 = int((preset[i][1] - preset[i][0]) * 0.4F + preset[i][0]);
                    int midPos2 = int((preset[i + 1][1] - preset[i + 1][0]) * 0.4F + preset[i + 1][0]);
                    if (randomRange(0, 2) == 1) {
                        setpos[i] = randomRange(std::min(midPos1, preset[i][0]), std::max(midPos1, preset[i][0]) + 1);
                        float multiplier = (setpos[i] - midPos1) / float(preset[i][0] - midPos1);
                        setpos[i + 1] = ((1 - multiplier) * (midPos2 - preset[i + 1][0])) + preset[i + 1][0];
                    } else {
                        setpos[i] = randomRange(std::min(midPos1, preset[i][0]), std::max(midPos1, preset[i][0]) + 1);
                        float multiplier = (setpos[i] - preset[i][1]) / float(preset[i][0] - preset[i][1]);
                        setpos[i + 1] = (multiplier * (preset[i + 1][1] - preset[i + 1][0])) + preset[i + 1][0];
                    }
                }
            }
        }
        animeTimerMs = millis() + randomRange(500, 3000);
    }
}

void manageServos(float dt) {
    bool moving = false;
    for (int i = 0; i < NUMBER_OF_SERVOS; i++) {
        float posError = setpos[i] - curpos[i];
        if (std::abs(posError) > CONTROLLER_THRESHOLD && (setpos[i] != -1)) {
            gpio_set_level(PIN_SERVO_ENABLE, 0);
            moving = true;
            bool dir = posError >= 0;
            float acceleration = accell[i];
            if ((curvel[i] * curvel[i] / (2 * accell[i])) > std::abs(posError)) acceleration = -accell[i];
            if (dir) curvel[i] += acceleration * dt / 1000.0F;
            else curvel[i] -= acceleration * dt / 1000.0F;
            curvel[i] = std::clamp(curvel[i], -maxvel[i], maxvel[i]);
            float dP = curvel[i] * dt / 1000.0F;
            curpos[i] = (std::abs(dP) < std::abs(posError)) ? curpos[i] + dP : setpos[i];
            pwm.setPwm(i, 0, static_cast<uint16_t>(curpos[i]));
        } else {
            curvel[i] = 0;
        }
    }

    if (moving) motorTimerMs = millis();
    else if (millis() - motorTimerMs >= SERVO_OFF_TIME_MS) {
        for (int i = 0; i < NUMBER_OF_SERVOS; i++) pwm.setPin(i, 0);
    }
}

void softStart(animation_t targetPos, int timeMs) {
    for (int i = 0; i < NUMBER_OF_SERVOS; i++) {
        if (targetPos.servos[i] >= 0) {
            curpos[i] = int(targetPos.servos[i] * 0.01F * (preset[i][1] - preset[i][0]) + preset[i][0]);
            int64_t endTime = millis() + timeMs / NUMBER_OF_SERVOS;
            while (millis() < endTime) {
                pwm.setPwm(i, 0, static_cast<uint16_t>(curpos[i]));
                delay_ms(10);
                pwm.setPin(i, 0);
                delay_ms(50);
            }
            pwm.setPwm(i, 0, static_cast<uint16_t>(curpos[i]));
            setpos[i] = curpos[i];
        }
    }
}

void manageMotors(float dt) {
    setpos[NUMBER_OF_SERVOS] = moveValue - turnValue;
    setpos[NUMBER_OF_SERVOS + 1] = moveValue + turnValue;
    if (setpos[NUMBER_OF_SERVOS] != 0) setpos[NUMBER_OF_SERVOS] -= turnOffset;
    if (setpos[NUMBER_OF_SERVOS + 1] != 0) setpos[NUMBER_OF_SERVOS + 1] += turnOffset;

    for (int i = NUMBER_OF_SERVOS; i < NUMBER_OF_SERVOS + 2; i++) {
        float velError = setpos[i] - curvel[i];
        if (std::abs(velError) > CONTROLLER_THRESHOLD && (setpos[i] != -1)) {
            float acceleration = accell[i];
            if (setpos[i] < curvel[i]) acceleration = -accell[i];
            else if (setpos[i] > curvel[i] && curvel[i] < 0) acceleration = accell[i];
            float dV = acceleration * dt / 1000.0F;
            curvel[i] = (std::abs(dV) < std::abs(velError)) ? curvel[i] + dV : setpos[i];
        } else {
            curvel[i] = setpos[i];
        }
        if (curvel[i] > 0) curvel[i] += motorDeadzone;
        else if (curvel[i] < 0) curvel[i] -= motorDeadzone;
        curvel[i] = std::clamp(curvel[i], -maxvel[i], maxvel[i]);
    }
    motor_l.setSpeed(curvel[NUMBER_OF_SERVOS]);
    motor_r.setSpeed(curvel[NUMBER_OF_SERVOS + 1]);
}

void checkBatteryLevel() {
    // adc1_get_raw：读取 ADC 原始值；这里使用 12 bit 量程，因此满刻度为 4095。
    int raw = adc1_get_raw(BATTERY_ADC_CHANNEL);
    float voltage = raw * 3.3F / 4095.0F;
    voltage = voltage / DIVIDER_SCALING_FACTOR;
    int percentage = int(100 * (voltage - BATTERY_MIN_VOLTAGE) / (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE));
    percentage = std::clamp(percentage, 0, 100);
    if constexpr (ENABLE_OLED) oled.displayLevel(percentage);
    ESP_LOGI(TAG, "Battery_%d", percentage);
}

void playStartupSound() {
    tone(311); delay_ms(650); tone(1046); delay_ms(500); noTone(); delay_ms(2000);
    for (uint32_t f : {523U, 587U, 659U, 698U, 784U, 880U, 988U}) { tone(f); delay_ms(300); }
    noTone(); delay_ms(1000);
}

esp_err_t setup() {
    ESP_RETURN_ON_ERROR(initGpio(), TAG, "GPIO 初始化失败");
    ESP_RETURN_ON_ERROR(initI2c(), TAG, "I2C 初始化失败");
    pwm = Pca9685(i2c_bus, PCA9685_I2C_ADDR);
    oled = OledDisplay(i2c_bus, OLED_I2C_ADDR);
    ESP_RETURN_ON_ERROR(initLedc(), TAG, "LEDC 初始化失败");
    ESP_RETURN_ON_ERROR(initUart(), TAG, "UART 初始化失败");
    ESP_RETURN_ON_ERROR(motor_l.begin(), TAG, "左电机初始化失败");
    ESP_RETURN_ON_ERROR(motor_r.begin(), TAG, "右电机初始化失败");
    ESP_RETURN_ON_ERROR(pwm.begin(), TAG, "PCA9685 初始化失败");
    ESP_RETURN_ON_ERROR(pwm.setPwmFrequency(60), TAG, "PCA9685 频率设置失败");
    for (int i = 0; i < NUMBER_OF_SERVOS; i++) pwm.setPin(i, 0);

    // adc1_config_width/adc1_config_channel_atten：设置 ADC 分辨率和衰减，保证电池分压输入可被 ESP32 采样。
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(BATTERY_ADC_CHANNEL, ADC_ATTEN_DB_11);

    if constexpr (ENABLE_OLED) {
        ESP_RETURN_ON_ERROR(oled.begin(), TAG, "OLED 初始化失败");
        oled.displayLevel(100);
    }

    ESP_LOGI(TAG, "--- Wall-E ESP-IDF Controller ---");
    if (queue.errors()) ESP_LOGE(TAG, "Unable to allocate memory for servo animation queue");
    gpio_set_level(PIN_SERVO_ENABLE, 0);
    playAnimation(0, queue);
    softStart(queue.pop(), 3500);
    playStartupSound();
    lastTimeUs = micros();
    ESP_LOGI(TAG, "Startup complete; entering main loop");
    return ESP_OK;
}
} // namespace

extern "C" void app_main(void) {
    ESP_ERROR_CHECK(setup());
    while (true) {
        pollSerial();
        manageAnimations();

        if (millis() - updateTimerMs >= SERVO_UPDATE_TIME_MS) {
            updateTimerMs = millis();
            int64_t newTime = micros();
            float dt = (newTime - lastTimeUs) / 1000.0F;
            lastTimeUs = newTime;
            manageServos(dt);
            manageMotors(dt);
        }

        if constexpr (ENABLE_BATTERY_LEVEL) {
            if (millis() - statusTimerMs >= STATUS_CHECK_TIME_MS) {
                statusTimerMs = millis();
                checkBatteryLevel();
            }
        }
        delay_ms(1);
    }
}

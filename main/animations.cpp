#include "animations.hpp"

#include "esp_log.h"

void playAnimation(int animation_no, Queue<animation_t> &queue) {
    switch (animation_no) {
        case 0:
            queue.push({1000, {50, 10, 0, 0, 0, 40, 40}});
            break;

        case 1:
            queue.push({2000, {50, 45, 90, 40, 40, 40, 40}});
            queue.push({700, {50, 45, 90, 40, 0, 40, 40}});
            queue.push({700, {50, 45, 90, 0, 0, 40, 40}});
            queue.push({700, {50, 45, 90, 0, 40, 40, 40}});
            queue.push({700, {50, 45, 90, 40, 40, 40, 40}});
            queue.push({400, {50, 45, 90, 0, 0, 40, 40}});
            queue.push({400, {50, 45, 90, 40, 40, 40, 40}});
            queue.push({2000, {50, 0, 60, 40, 40, 40, 40}});
            queue.push({1000, {50, 0, 60, 0, 0, 40, 40}});
            break;

        case 2:
            queue.push({3000, {48, 40, 0, 35, 45, 60, 59}});
            queue.push({1500, {48, 40, 20, 100, 0, 80, 80}});
            queue.push({3000, {0, 40, 40, 100, 0, 80, 80}});
            queue.push({1500, {48, 60, 100, 40, 40, 100, 100}});
            queue.push({1500, {48, 40, 30, 45, 35, 0, 0}});
            queue.push({1500, {34, 34, 10, 14, 100, 0, 0}});
            queue.push({1500, {48, 60, 20, 35, 45, 60, 59}});
            queue.push({3000, {100, 20, 50, 40, 40, 60, 100}});
            queue.push({1500, {48, 15, 0, 0, 0, 0, 0}});
            queue.push({1000, {50, 10, 0, 0, 0, 40, 40}});
            break;

        default:
            // ESP_LOGW：ESP-IDF 日志 API，W 表示 warning，用于提示无效动画编号但不中断程序。
            ESP_LOGW("animations", "Invalid animation requested: %d", animation_no);
            break;
    }
}

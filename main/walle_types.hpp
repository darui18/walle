#pragma once

#include <cstdint>

static constexpr int NUMBER_OF_SERVOS = 7;

struct animation_t {
    uint16_t timer;
    int8_t servos[NUMBER_OF_SERVOS];
};

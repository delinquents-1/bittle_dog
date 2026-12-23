#pragma once
#include <stdint.h>
inline uint32_t fakeRandom=100;
inline uint32_t esp_random() { return ++fakeRandom; }

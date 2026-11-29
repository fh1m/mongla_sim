#pragma once
#include <Arduino.h>

// A cooperative host tick, not FreeRTOS jitter or physical time.
using TickType_t = uint32_t;
constexpr uint32_t pdTRUE = 1;
constexpr uint32_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
inline uint32_t xTaskGetTickCount() { return millis(); }
inline uint32_t uxTaskGetStackHighWaterMark(void*) { return 0; }
void vTaskDelayUntil(TickType_t* last, TickType_t period);
inline constexpr uint32_t portMAX_DELAY = UINT32_MAX;
inline void vTaskDelay(uint32_t ticks) { simulated_ms += ticks; }

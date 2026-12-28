// Same signatures as ESP-IDF 4.4, which the pinned Arduino core uses.
#pragma once
#include <stdint.h>
#include <stdlib.h>

typedef int esp_err_t;
#define ESP_ERROR_CHECK(expression) do { if ((expression) != 0) abort(); } while (0)

esp_err_t esp_task_wdt_init(uint32_t timeoutSeconds, bool panic);
esp_err_t esp_task_wdt_add(void* task);
esp_err_t esp_task_wdt_reset();

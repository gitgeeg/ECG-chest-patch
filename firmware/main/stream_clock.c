#include "stream_clock.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static portMUX_TYPE clock_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t utc_offset;

bool stream_clock_sync(uint64_t mono_us, uint64_t utc_us)
{
    uint64_t now = esp_timer_get_time();
    if (mono_us > now || now - mono_us > 10000000 || utc_us < 1577836800000000ULL ||
        utc_us >= 4102444800000000ULL) return false;
    taskENTER_CRITICAL(&clock_lock);
    utc_offset = (int64_t)utc_us - (int64_t)mono_us;
    taskEXIT_CRITICAL(&clock_lock);
    return true;
}

uint64_t stream_clock_utc(uint64_t mono_us)
{
    taskENTER_CRITICAL(&clock_lock);
    int64_t offset = utc_offset;
    taskEXIT_CRITICAL(&clock_lock);
    return offset ? (int64_t)mono_us + offset : 0;
}

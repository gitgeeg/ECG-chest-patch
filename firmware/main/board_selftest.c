#include "board_selftest.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static board_selftest_t s_status = {.battery_mv = UINT16_MAX};

void board_selftest_battery(uint8_t init, uint8_t read, uint16_t mv)
{
    taskENTER_CRITICAL(&s_lock);
    if (s_status.battery_init != init || s_status.battery_read != read || s_status.battery_mv != mv) {
        s_status.battery_init = init;
        s_status.battery_read = read;
        s_status.battery_mv = mv;
    }
    taskEXIT_CRITICAL(&s_lock);
}

void board_selftest_imu(uint8_t init, uint8_t data)
{
    taskENTER_CRITICAL(&s_lock);
    if (s_status.imu_init != init || s_status.imu_data != data) {
        s_status.imu_init = init;
        s_status.imu_data = data;
    }
    taskEXIT_CRITICAL(&s_lock);
}

void board_selftest_ads(uint8_t init, uint8_t id, uint8_t stream, uint32_t attempts)
{
    taskENTER_CRITICAL(&s_lock);
    if (s_status.ads_init != init || s_status.ads_id != id ||
        s_status.ads_stream != stream || s_status.ads_attempts != attempts) {
        s_status.ads_init = init;
        s_status.ads_id = id;
        s_status.ads_stream = stream;
        s_status.ads_attempts = attempts;
    }
    taskEXIT_CRITICAL(&s_lock);
}

board_selftest_t board_selftest_snapshot(void)
{
    taskENTER_CRITICAL(&s_lock);
    board_selftest_t copy = s_status;
    taskEXIT_CRITICAL(&s_lock);
    return copy;
}

void board_selftest_ads_stats(const board_selftest_t *stats)
{
    taskENTER_CRITICAL(&s_lock);
    s_status.drdy_total = stats->drdy_total;
    s_status.missed_total = stats->missed_total;
    s_status.spi_errors_total = stats->spi_errors_total;
    s_status.invalid_total = stats->invalid_total;
    s_status.last_status = stats->last_status;
    s_status.last_anomaly_seq = stats->last_anomaly_seq;
    s_status.last_anomaly_us = stats->last_anomaly_us;
    s_status.last_anomaly_kind = stats->last_anomaly_kind;
    s_status.ch1_min = stats->ch1_min;
    s_status.ch1_max = stats->ch1_max;
    s_status.ch2_min = stats->ch2_min;
    s_status.ch2_max = stats->ch2_max;
    s_status.saturation_count = stats->saturation_count;
    s_status.ads_sps = stats->ads_sps;
    s_status.loff_now = stats->loff_now;
    s_status.loff_or = stats->loff_or;
    taskEXIT_CRITICAL(&s_lock);
}

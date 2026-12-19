#ifndef BOARD_SELFTEST_H_
#define BOARD_SELFTEST_H_

#include <stdint.h>

enum selftest_check {
    CHECK_PENDING = 0, CHECK_PASS, CHECK_FAIL, CHECK_POLL
};

enum selftest_ads {
    ADS_CHECK_CONFIGURING = 0, ADS_CHECK_SETTLING, ADS_CHECK_WAIT_DRDY,
    ADS_CHECK_NO_DRDY, ADS_CHECK_BAD_FRAME, ADS_CHECK_START_FAILED,
    ADS_CHECK_RUNNING, ADS_CHECK_STOPPED, ADS_CHECK_CONFIG_FAILED,
    ADS_CHECK_IRQ_FAILED, ADS_CHECK_WORKER_FAILED
};

typedef struct {
    uint32_t ads_attempts;
    uint16_t battery_mv;
    uint8_t battery_init, battery_read;
    uint8_t imu_init, imu_data;
    uint8_t ads_init, ads_id, ads_stream;
    uint32_t drdy_total, missed_total, spi_errors_total, invalid_total;
    uint32_t last_status;
    uint32_t last_anomaly_seq;
    uint64_t last_anomaly_us;
    uint8_t last_anomaly_kind;
    int32_t ch1_min, ch1_max, ch2_min, ch2_max;
    uint16_t saturation_count, ads_sps;
    uint8_t loff_now, loff_or;
} board_selftest_t;

/* Each worker publishes only its own fields. TX takes a consistent snapshot
 * without waiting for initialization, SPI, I2C or ADC. */
void board_selftest_battery(uint8_t init, uint8_t read, uint16_t mv);
void board_selftest_imu(uint8_t init, uint8_t data);
void board_selftest_ads(uint8_t init, uint8_t id, uint8_t stream, uint32_t attempts);
board_selftest_t board_selftest_snapshot(void);
void board_selftest_ads_stats(const board_selftest_t *stats);

#endif

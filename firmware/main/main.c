/*
 * Integrated ADS1292R ECG/respiration + BMI270 acquisition over BLE for ESP32-H2.
 *
 * DATA 0x04 layout v3: first DRDY sequence, reserved u32, version/zero/
 * count/flags, config revision and epoch, first mono/UTC us (u64), SPS u16,
 * then per edge: elapsed us u16 + signed CH1/CH2 int24 BE.
 * IMU 0x05 uses mono/UTC u64 and sensor time; combined STATUS 0x06 v2
 * carries all health/ADS stats. See docs/ECG_BLE_RX.md for the wire layouts.
 *
 * Default sink: the existing ECG-H2 BLE notification stream carries all packet types.
 * Optional USB debug mirror: one text line per packet, "P,<HEX>\r\n"; disabled
 * by default. Native USB Serial/JTAG remains available for flashing and logs.
 */

#include <inttypes.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "ads1292r_driver.h"
#include "ble_link.h"
#include "battery_adc.h"
#include "bmi270_driver.h"
#include "board_selftest.h"
#include "stream_clock.h"
#include "power_shutdown.h"

/* USB text output is debug only; the normal data path is BLE. */
#ifndef USB_DEBUG_OUTPUT
#define USB_DEBUG_OUTPUT 0
#endif

static const char *TAG = "main";
static ads1292r_dev_t s_ads1292r;
/* One ISR writer, one task reader on the single-core H2. Never reset this
 * counter during reconfiguration; each sensor has its own GPIO handler. */
static volatile uint32_t s_drdy_irq_total;
static uint64_t s_drdy_irq_us;
static portMUX_TYPE s_drdy_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_drdy_isr_ready;
#define ADS_START_INTERVAL_US 500000LL
#define ADS_INIT_RETRY_US     5000000LL
#define ADS_DRDY_LOG_MS     5000
static struct {
    uint32_t spi_reads_total, spi_errors_total, invalid_total, valid_total;
    uint32_t timeouts_total, last_status;
    uint32_t last_anomaly_seq;
    uint64_t last_anomaly_us;
    uint8_t last_anomaly_kind;
    uint32_t log_irq, log_valid;
    int64_t log_us;
} s_drdy_diag;

#define RUN_STATUS_GPIO      GPIO_NUM_13
#define RUN_STATUS_ENABLE    1          /* set 0 for production / low power */

static QueueHandle_t s_control_queue;
static ads_control_config_t s_control_config;
static uint8_t s_control_state = ADS_CONTROL_STARTING;
static uint32_t s_config_revision, s_acquisition_epoch;
static int64_t s_last_control_report_us;

#define ECG_TASK_STACK_SIZE  5120
#define ECG_SETUP_PRIORITY   11
/* Above the NimBLE host task (21) so a DRDY notification is serviced before
 * the next conversion; the ADS only keeps the latest frame in RDATAC. The
 * task blocks on the notification and each read is short, so it will not
 * starve the host. BLE controller ISR work still preempts it. */
#define ECG_TASK_PRIORITY    22

#define BATTERY_REPORT_MS    5000
#define DATA_HEADER_BYTES    38
#define DATA_POINT_BYTES     8
#define DATA_MAX_POINTS      ((UINT8_MAX - DATA_HEADER_BYTES) / DATA_POINT_BYTES)
#define DATA_MAX_AGE_US      40000

#define PKT_SYNC0            0xA5
#define PKT_SYNC1            0x5A
#define PKT_TYPE_DATA        0x04
#define PKT_TYPE_CONTROL     0x03
#define PKT_TYPE_IMU         0x05 /* BMI270: raw accel/gyro + latest temperature. */
#define PKT_TYPE_SELFTEST    0x06
#define IMU_PAYLOAD_BYTES    40
#define PKT_MAX              (6 + UINT8_MAX)

/* STATUS word: 1100 + LOFF_STAT[4:0] + GPIO[1:0] + 0...; bits 19..15 = LOFF_STAT. */
#define LOFF_MASK_CH2        0x0C       /* IN2N_OFF | IN2P_OFF (only CH2 electrodes are sensed) */

static const char s_hex[] = "0123456789ABCDEF";

/* ------------------------------------------------------------------ */
/* Utilities                                                           */
/* ------------------------------------------------------------------ */

/* CRC-16/CCITT-FALSE, table driven (table built once at startup). */
static uint16_t s_crc_table[256];

static void crc16_init_table(void)
{
    for (int b = 0; b < 256; ++b) {
        uint16_t crc = (uint16_t)(b << 8);
        for (int i = 0; i < 8; ++i) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
        s_crc_table[b] = crc;
    }
}

static uint16_t crc16_ccitt(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc = (uint16_t)((crc << 8) ^ s_crc_table[(uint8_t)((crc >> 8) ^ *d++)]);
    }
    return crc;
}

static inline int32_t sign24(const uint8_t *p)
{
    int32_t v = ((int32_t)p[0] << 16) | ((int32_t)p[1] << 8) | p[2];
    return (v & 0x800000) ? (v | ~0xFFFFFF) : v;
}

static inline uint8_t *put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static inline uint8_t *put_u32(uint8_t *p, uint32_t v) { p = put_u16(p, (uint16_t)v); return put_u16(p, (uint16_t)(v >> 16)); }
static inline uint8_t *put_u64(uint8_t *p, uint64_t v) { p = put_u32(p, (uint32_t)v); return put_u32(p, (uint32_t)(v >> 32)); }
static inline uint8_t *put_i16(uint8_t *p, int16_t v) { return put_u16(p, (uint16_t)v); }
static inline uint8_t *put_i32(uint8_t *p, int32_t v) { return put_u32(p, (uint32_t)v); }

/* ------------------------------------------------------------------ */
/* Sinks                                                               */
/* ------------------------------------------------------------------ */

static void sink_usb(const uint8_t *pkt, size_t len)
{
    char line[PKT_MAX * 2 + 8];
    size_t pos = 0;
    line[pos++] = 'P';
    line[pos++] = ',';
    for (size_t i = 0; i < len; ++i) {
        line[pos++] = s_hex[pkt[i] >> 4];
        line[pos++] = s_hex[pkt[i] & 0x0F];
    }
    line[pos++] = '\r';
    line[pos++] = '\n';
    if (fwrite(line, 1, pos, stdout) != pos) {
        clearerr(stdout);
    }
}

static uint8_t s_pkt[PKT_MAX];

/* BLE transmit is decoupled from acquisition: ecg_task only enqueues finished
 * packets; ble_tx_task (low priority) hands them to the NimBLE host. */
#define TX_QUEUE_DEPTH       24
#define TX_CONTROL_RESERVE   4
#define BLE_TX_TASK_PRIORITY 4
#define BLE_TX_STACK_SIZE    4096 /* Also owns NVS/NimBLE startup. */
#define SELFTEST_HEARTBEAT_US 1000000LL
#define STATUS_PAYLOAD_BYTES 93
#define TX_LOSS_LOG_US       5000000LL

typedef struct {
    uint32_t session;
    uint16_t len;
    uint8_t  data[PKT_MAX];
} tx_item_t;

static QueueHandle_t s_tx_queue;
static volatile uint32_t s_tx_queue_full;

static size_t frame_packet(uint8_t *packet, uint8_t type, const uint8_t *payload, size_t len)
{
    packet[0] = PKT_SYNC0;
    packet[1] = PKT_SYNC1;
    packet[2] = type;
    packet[3] = (uint8_t)len;
    memcpy(&packet[4], payload, len);
    put_u16(&packet[4 + len], crc16_ccitt(&packet[2], 2 + len));
    return len + 6;
}

static bool send_status(uint32_t session, const board_selftest_t *status)
{
    uint8_t payload[STATUS_PAYLOAD_BYTES], packet[STATUS_PAYLOAD_BYTES + 6];
    uint8_t *p = payload;
    *p++ = 2;
    p = put_u32(p, status->ads_attempts);
    p = put_u16(p, status->battery_mv);
    *p++ = status->battery_init;
    *p++ = status->battery_read;
    *p++ = status->imu_init;
    *p++ = status->imu_data;
    *p++ = status->ads_init;
    *p++ = status->ads_id;
    *p++ = status->ads_stream;
    uint64_t now = esp_timer_get_time();
    p = put_u64(p, now);
    p = put_u64(p, stream_clock_utc(now));
    p = put_u32(p, status->drdy_total);
    p = put_u32(p, status->missed_total);
    p = put_u32(p, status->spi_errors_total);
    p = put_u32(p, status->invalid_total);
    p = put_u32(p, status->last_status);
    p = put_i32(p, status->ch1_min);
    p = put_i32(p, status->ch1_max);
    p = put_i32(p, status->ch2_min);
    p = put_i32(p, status->ch2_max);
    p = put_u16(p, status->saturation_count);
    p = put_u16(p, status->ads_sps);
    *p++ = status->loff_now;
    *p++ = status->loff_or;
    p = put_u32(p, status->last_anomaly_seq);
    p = put_u64(p, status->last_anomaly_us);
    *p++ = status->last_anomaly_kind;
    p = put_u32(p, __atomic_load_n(&s_tx_queue_full, __ATOMIC_RELAXED));
    p = put_u32(p, ble_link_dropped());
    size_t len = frame_packet(packet, PKT_TYPE_SELFTEST, payload, p - payload);
    return ble_link_send(session, packet, len);
}

static void ble_tx_task(void *arg)
{
    (void)arg;
    power_shutdown_checkpoint(POWER_WORKER_BLE_TX);
    esp_err_t err = ble_link_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BLE init failed: %s; sensors still run", esp_err_to_name(err));
        for (;;) {
            power_shutdown_checkpoint(POWER_WORKER_BLE_TX);
            power_shutdown_wait(1000);
        }
    }
    tx_item_t item;
    bool have_item = false, announced = false;
    uint32_t session = 0;
    int64_t last_report = 0, last_loss_check = 0;
    uint32_t logged_queue_drops = 0, logged_notify_failures = 0;
    while (true) {
        power_shutdown_checkpoint(POWER_WORKER_BLE_TX);
        /* Wait at most 30 ms so health updates do not depend on data traffic. */
        if (!have_item) have_item = xQueueReceive(s_tx_queue, &item, pdMS_TO_TICKS(30)) == pdTRUE;
        power_shutdown_checkpoint(POWER_WORKER_BLE_TX);
        uint32_t current = ble_link_session();
        if (current != session) {
            session = current;
            announced = false;
        }
        if (have_item && item.session != session) have_item = false;
        int64_t now = esp_timer_get_time();
        if (now - last_loss_check >= TX_LOSS_LOG_US) {
            last_loss_check = now;
            uint32_t queue_drops = __atomic_load_n(&s_tx_queue_full, __ATOMIC_RELAXED);
            uint32_t notify_failures = ble_link_dropped();
            if (queue_drops != logged_queue_drops || notify_failures != logged_notify_failures) {
                ESP_LOGW(TAG, "BLE TX loss: queue_drops=%" PRIu32 " (+%" PRIu32 ")"
                         " notify_failures=%" PRIu32 " (+%" PRIu32 ")",
                         queue_drops, queue_drops - logged_queue_drops,
                         notify_failures, notify_failures - logged_notify_failures);
                logged_queue_drops = queue_drops;
                logged_notify_failures = notify_failures;
            }
        }
        if (session == 0) continue;
        board_selftest_t status = board_selftest_snapshot();
        if (!announced || now - last_report >= SELFTEST_HEARTBEAT_US) {
            if (send_status(session, &status)) {
                announced = true;
                last_report = now;
            } else if (!announced) {
                /* Never send ECG/IMU/control ahead of the initial snapshot. */
                power_shutdown_wait(30);
                continue;
            }
        }
        if (have_item) {
            (void)ble_link_send(session, item.data, item.len);
            have_item = false;
        }
    }
}

/* Dispatch one complete framed packet.  This is deliberately independent
 * of the ECG staging buffer so the BMI270 task can enqueue IMU packets while
 * the ECG task is assembling its next DATA/STATUS packet. */
static void dispatch_packet(const uint8_t *packet, size_t total)
{
    if (power_shutdown_requested()) return;
    uint32_t session = ble_link_session();
    if (s_tx_queue != NULL && session != 0) {
        tx_item_t item = {.session = session, .len = (uint16_t)total};
        /* Keep replies in FIFO order with data, but reserve space for them.
         * No producer, even a remote control reply, waits on BLE. */
        if (packet[2] != PKT_TYPE_CONTROL && uxQueueSpacesAvailable(s_tx_queue) <= TX_CONTROL_RESERVE) {
            (void)__atomic_fetch_add(&s_tx_queue_full, 1, __ATOMIC_RELAXED);
        } else {
            memcpy(item.data, packet, total);
            if (xQueueSend(s_tx_queue, &item, 0) != pdTRUE) {
                (void)__atomic_fetch_add(&s_tx_queue_full, 1, __ATOMIC_RELAXED);
            }
        }
    }

#if USB_DEBUG_OUTPUT
    /* USB text output is debug-only and disabled by default. */
    sink_usb(packet, total);
#else
    (void)sink_usb;
#endif
}

static void emit_packet_bytes(uint8_t type, const uint8_t *payload,
                              size_t payload_len)
{
    uint8_t packet[PKT_MAX];
    if (payload_len > PKT_MAX - 6) {
        ESP_LOGE(TAG, "payload too large: %u", (unsigned)payload_len);
        return;
    }
    size_t len = frame_packet(packet, type, payload, payload_len);
    dispatch_packet(packet, len);
}

/* Build framing around payload already placed at s_pkt[4..] and dispatch. */
static void emit_packet(uint8_t type, size_t payload_len)
{
    emit_packet_bytes(type, &s_pkt[4], payload_len);
}

/* ------------------------------------------------------------------ */
/* BMI270 integrated stream                                            */
/* ------------------------------------------------------------------ */

#define BMI270_TASK_STACK_SIZE       6144
#define BMI270_TASK_PRIORITY         10
#define BMI270_INT_TIMEOUT_MS        60
#define BMI270_TEMP_INTERVAL_US      5000000LL
#define BMI270_DIAG_INTERVAL_US      5000000LL
#define BMI270_DATA_TIMEOUT_US       500000LL
#define BMI270_IRQ_TIMEOUT_US        200000LL

/* IMU payload (little endian, 40 bytes):
 *   sequence u32, timestamp_us u64, utc_us u64, sensor_time u32,
 *   status u8, flags u8,
 *   accel x/y/z i16, gyro x/y/z i16, temperature_c100 i16.
 * flags bit0=sample came from INT1, bit1=temperature valid,
 * bit2=accelerometer DRDY, bit3=gyroscope DRDY. */
static void emit_imu_packet(const bmi270_data_t *sample, uint32_t sequence,
                            uint64_t timestamp_us, bool via_interrupt,
                            bool temp_valid, int16_t temp_c100)
{
    uint8_t payload[IMU_PAYLOAD_BYTES];
    uint8_t *p = payload;
    uint8_t flags = (via_interrupt ? 0x01 : 0) |
                    (temp_valid ? 0x02 : 0) |
                    ((sample->status & BMI270_DRDY_ACC) ? 0x04 : 0) |
                    ((sample->status & BMI270_DRDY_GYR) ? 0x08 : 0);
    p = put_u32(p, sequence);
    p = put_u64(p, timestamp_us);
    p = put_u64(p, stream_clock_utc(timestamp_us));
    p = put_u32(p, sample->sensor_time);
    *p++ = sample->status;
    *p++ = flags;
    p = put_i16(p, sample->acc_x);
    p = put_i16(p, sample->acc_y);
    p = put_i16(p, sample->acc_z);
    p = put_i16(p, sample->gyr_x);
    p = put_i16(p, sample->gyr_y);
    p = put_i16(p, sample->gyr_z);
    p = put_i16(p, temp_valid ? temp_c100 : INT16_MIN);
    emit_packet_bytes(PKT_TYPE_IMU, payload, (size_t)(p - payload));
}

static void bmi270_task(void *arg)
{
    (void)arg;
    bool ready = false;
    bool irq_ready = false;
    bool temp_valid = false;
    int16_t temp_c100 = 0;
    uint32_t sequence = 0;
    uint32_t read_failures = 0;
    int64_t next_temp = 0;
    int64_t next_diag = 0;
    int64_t data_check_started = 0, last_acc = 0, last_gyr = 0, last_irq = 0;

    while (true) {
        power_shutdown_checkpoint(POWER_WORKER_BMI270);
        if (!ready) {
            board_selftest_imu(CHECK_PENDING, CHECK_PENDING);
            ESP_LOGI(TAG, "initializing BMI270 (I2C SDA=%d SCL=%d INT1=GPIO%d)",
                     BMI270_I2C_SDA_IO, BMI270_I2C_SCL_IO, BMI270_INT1_IO);
            if (!bmi270_driver_init()) {
                board_selftest_imu(CHECK_FAIL, CHECK_PENDING);
                ESP_LOGW(TAG, "BMI270 unavailable; ECG/BLE continues, retrying in 5 s");
                bmi270_driver_deinit();
                power_shutdown_wait(5000);
                continue;
            }
            irq_ready = bmi270_driver_start_data_ready_int();
            board_selftest_imu(CHECK_PASS, CHECK_PENDING);
            ready = true;
            temp_valid = false;
            next_temp = 0;
            next_diag = 0;
            read_failures = 0;
            data_check_started = esp_timer_get_time();
            last_acc = last_gyr = last_irq = 0;
            ESP_LOGI(TAG, "BMI270 integrated stream enabled: accel/gyro 25 Hz, temp 5 s");
        }

        /* A timeout deliberately falls back to a direct read.  The packet
         * records POLL in flags, so the PC side can distinguish a missing
         * interrupt from a normal INT1-triggered sample. */
        if (!irq_ready) power_shutdown_wait(40);
        bool via_interrupt = irq_ready && bmi270_driver_wait_data_ready(BMI270_INT_TIMEOUT_MS);
        power_shutdown_checkpoint(POWER_WORKER_BMI270);
        int64_t now = esp_timer_get_time();
        uint64_t capture_us = via_interrupt ? bmi270_driver_last_irq_us() : (uint64_t)now;
        if (via_interrupt) last_irq = now;
        bmi270_data_t sample;
        if (!bmi270_driver_read(&sample)) {
            if (now - (last_acc ? last_acc : data_check_started) >= BMI270_DATA_TIMEOUT_US ||
                now - (last_gyr ? last_gyr : data_check_started) >= BMI270_DATA_TIMEOUT_US) {
                board_selftest_imu(CHECK_PASS, CHECK_FAIL);
            }
            if (++read_failures >= 5) {
                board_selftest_imu(CHECK_PASS, CHECK_FAIL);
                ESP_LOGW(TAG, "BMI270 read failed repeatedly; restarting driver");
                bmi270_driver_deinit();
                ready = false;
                power_shutdown_wait(1000);
            }
            power_shutdown_wait(20);
            continue;
        }
        if (via_interrupt && bmi270_driver_last_irq_us() != capture_us) {
            /* The live register values may belong to the later interrupt. */
            continue;
        }
        read_failures = 0;
        uint8_t fresh = sample.status & (BMI270_DRDY_ACC | BMI270_DRDY_GYR);
        /* The accel and gyro ready bits need not occur in the same read. */
        if (fresh & BMI270_DRDY_ACC) last_acc = now;
        if (fresh & BMI270_DRDY_GYR) last_gyr = now;
        if (last_acc && last_gyr && now - last_acc < BMI270_DATA_TIMEOUT_US &&
            now - last_gyr < BMI270_DATA_TIMEOUT_US) {
            board_selftest_imu(CHECK_PASS, last_irq != 0 && now - last_irq < BMI270_IRQ_TIMEOUT_US
                                          ? CHECK_PASS : CHECK_POLL);
        } else if (now - (last_acc ? last_acc : data_check_started) >= BMI270_DATA_TIMEOUT_US ||
                   now - (last_gyr ? last_gyr : data_check_started) >= BMI270_DATA_TIMEOUT_US) {
            board_selftest_imu(CHECK_PASS, CHECK_FAIL);
        }
        if (fresh == 0) {
            continue;
        }

        if (now >= next_temp) {
            int16_t candidate = 0;
            if (bmi270_driver_read_temp(&candidate)) {
                temp_c100 = candidate;
                temp_valid = true;
            } else {
                temp_valid = false;
            }
            next_temp = now + BMI270_TEMP_INTERVAL_US;
        }

        emit_imu_packet(&sample, ++sequence, capture_us, via_interrupt,
                        temp_valid, temp_c100);

        if (now >= next_diag) {
            bmi270_diagnostics_t diagnostic;
            if (bmi270_driver_diagnostics(&diagnostic)) {
                ESP_LOGI(TAG, "BMI270 irq=%" PRIu32 " coalesced=%" PRIu32
                         " status=0x%04X int1=%d", diagnostic.int1_events,
                         diagnostic.coalesced_events, diagnostic.int_status,
                         diagnostic.int1_level);
            }
            next_diag = now + BMI270_DIAG_INTERVAL_US;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Acquisition state                                                   */
/* ------------------------------------------------------------------ */

typedef struct {
    uint8_t points[DATA_MAX_POINTS * DATA_POINT_BYTES];
    uint8_t count, flags;
    uint32_t first_seq;
    uint64_t first_us;
    uint16_t sps;
    uint32_t missed;
    uint16_t saturation;
    uint8_t loff_now, loff_or;
    int32_t ch1_min, ch1_max, ch2_min, ch2_max;
    bool stats_valid;
    int64_t stats_window_us;
} acq_t;

static acq_t g;

static void stats_reset_window(void)
{
    g.saturation = 0;
    g.loff_or = g.loff_now;
    g.stats_valid = false;
    g.stats_window_us = esp_timer_get_time();
}

static void publish_ads_stats(void)
{
    board_selftest_t stats = {
        .drdy_total = s_drdy_irq_total, .missed_total = g.missed,
        .spi_errors_total = s_drdy_diag.spi_errors_total, .invalid_total = s_drdy_diag.invalid_total,
        .last_status = s_drdy_diag.last_status, .ads_sps = g.sps,
        .last_anomaly_seq = s_drdy_diag.last_anomaly_seq,
        .last_anomaly_us = s_drdy_diag.last_anomaly_us,
        .last_anomaly_kind = s_drdy_diag.last_anomaly_kind,
        .saturation_count = g.saturation, .loff_now = g.loff_now, .loff_or = g.loff_or,
        .ch1_min = g.stats_valid ? g.ch1_min : 0, .ch1_max = g.stats_valid ? g.ch1_max : 0,
        .ch2_min = g.stats_valid ? g.ch2_min : 0, .ch2_max = g.stats_valid ? g.ch2_max : 0,
    };
    board_selftest_ads_stats(&stats);
}

static void flush_data_packet(void)
{
    if (g.count == 0) return;
    uint8_t *p = &s_pkt[4];
    p = put_u32(p, g.first_seq);
    p = put_u32(p, 0); /* reserved */
    *p++ = 3; /* DATA layout version, distinguished from legacy nblk at offset 9. */
    *p++ = 0;
    *p++ = g.count;
    *p++ = g.flags;
    p = put_u32(p, s_config_revision);
    p = put_u32(p, s_acquisition_epoch);
    p = put_u64(p, g.first_us);
    p = put_u64(p, stream_clock_utc(g.first_us));
    p = put_u16(p, g.sps);
    size_t body = g.count * DATA_POINT_BYTES;
    memcpy(p, g.points, body);
    p += body;
    emit_packet(PKT_TYPE_DATA, (size_t)(p - &s_pkt[4]));
    g.count = 0;
    g.flags = 0;
}

static unsigned ads_batch_limit(void)
{
    /* Pack into one notification with a healthy MTU. Tiny MTUs need
     * fragments already for the header, so amortize around 160 bytes. */
    unsigned bytes = ble_link_payload_limit();
    if (bytes < 100) {
        bytes *= (160 + bytes - 1) / bytes;
    }
    unsigned points = (bytes - DATA_HEADER_BYTES - 6) / DATA_POINT_BYTES;
    return points < DATA_MAX_POINTS ? points : DATA_MAX_POINTS;
}

static void handle_frame(const uint8_t raw[9], uint32_t seq, uint64_t us)
{
    if (g.count != 0 &&
        (seq != g.first_seq + g.count || us - g.first_us >= DATA_MAX_AGE_US ||
         g.count >= ads_batch_limit())) flush_data_packet();
    if (g.count == 0) {
        g.first_seq = seq;
        g.first_us = us;
    }
    uint8_t *p = &g.points[g.count * DATA_POINT_BYTES];
    p = put_u16(p, us - g.first_us);
    memcpy(p, &raw[3], 6); /* CH1 then CH2, signed 24-bit BE. */
    ++g.count;

    uint8_t loff = (s_drdy_diag.last_status >> 15) & 0x1F;
    g.loff_now = loff;
    g.loff_or |= loff;
    uint8_t sense = s_control_config.values[ads_control_reg_index(ADS1292_REG_LOFFSENS)];
    if (loff & sense & LOFF_MASK_CH2) g.flags |= 0x01;
    if (loff & sense & 0x03) g.flags |= 0x04;
    if ((s_control_config.values[ads_control_reg_index(ADS1292_REG_RLDSENS)] & 0x10) &&
        (loff & 0x10)) g.flags |= 0x08;

    int32_t ch1 = sign24(&raw[3]), ch2 = sign24(&raw[6]);
    if (!g.stats_valid) {
        g.ch1_min = g.ch1_max = ch1;
        g.ch2_min = g.ch2_max = ch2;
        g.stats_valid = true;
    } else {
        if (ch1 < g.ch1_min) g.ch1_min = ch1;
        if (ch1 > g.ch1_max) g.ch1_max = ch1;
        if (ch2 < g.ch2_min) g.ch2_min = ch2;
        if (ch2 > g.ch2_max) g.ch2_max = ch2;
    }
    if ((ch2 >= 0x7FFF00 || ch2 <= -0x7FFF00) && g.saturation != UINT16_MAX) ++g.saturation;
    if (g.count >= ads_batch_limit()) flush_data_packet();
}

/* All commands are serialized on the acquisition task. The NimBLE callback
 * validates the complete batch and copies it into this bounded mailbox. */
static bool receive_control(const ads_control_command_t *command)
{
    return !power_shutdown_requested() && s_control_queue &&
           xQueueSend(s_control_queue, command, 0) == pdTRUE;
}

static void emit_control(const ads_control_command_t *command, uint8_t result)
{
    size_t n = ads_control_reply(&s_pkt[4], command, result, s_control_state,
                                s_config_revision, s_acquisition_epoch, &s_control_config);
    emit_packet(PKT_TYPE_CONTROL, n);
}

static void report_control(void)
{
    s_last_control_report_us = esp_timer_get_time();
    const ads_control_command_t query = {.opcode = ADS_CONTROL_QUERY, .request_id = 0};
    emit_control(&query, ADS_CONTROL_OK);
}

static void clear_acquisition_window(void)
{
    g.count = 0;
    g.flags = 0;
    g.loff_now = 0;
    stats_reset_window();
}

static void update_run_status(void)
{
#if RUN_STATUS_ENABLE
    int level = s_control_state == ADS_CONTROL_RUNNING ? (int)((esp_timer_get_time() / 2000000LL) & 1) : 0;
    gpio_set_level(RUN_STATUS_GPIO, level);
#endif
}

/* ADC sampling never runs in the high-priority 2 ms ECG path. */
static void battery_task(void *arg)
{
    (void)arg;
    bool ready = false;
    int64_t next_read_us = esp_timer_get_time();
    while (true) {
        power_shutdown_checkpoint(POWER_WORKER_BATTERY);
        if (!ready) {
            ready = battery_adc_init();
            if (ready) board_selftest_battery(CHECK_PASS, CHECK_PENDING, UINT16_MAX);
        }
        uint32_t mv = 0;
        bool valid = ready && battery_adc_read_mv(&mv) && mv < UINT16_MAX;
        board_selftest_battery(ready ? CHECK_PASS : CHECK_FAIL,
                              ready ? (valid ? CHECK_PASS : CHECK_FAIL) : CHECK_PENDING,
                              valid ? (uint16_t)mv : UINT16_MAX);
        next_read_us += BATTERY_REPORT_MS * 1000LL;
        int64_t remaining_us = next_read_us - esp_timer_get_time();
        if (remaining_us > 0) power_shutdown_wait((uint32_t)((remaining_us + 999) / 1000));
        else next_read_us = esp_timer_get_time();
    }
}

/* ------------------------------------------------------------------ */
/* DRDY interrupt + acquisition task                                   */
/* ------------------------------------------------------------------ */

static void IRAM_ATTR drdy_isr(void *arg)
{
    TaskHandle_t task = (TaskHandle_t)arg;
    portENTER_CRITICAL_ISR(&s_drdy_lock);
    s_drdy_irq_us = esp_timer_get_time();
    ++s_drdy_irq_total;
    portEXIT_CRITICAL_ISR(&s_drdy_lock);
    if (task == NULL) return;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    if (woken) {
        portYIELD_FROM_ISR();
    }
}

static bool set_drdy_interrupt_enabled(bool enabled)
{
    if (!s_drdy_isr_ready) {
        ESP_LOGE(TAG, "ADS DRDY GPIO%d handler is not ready", s_ads1292r.drdy_pin);
        return false;
    }
    esp_err_t err = enabled ? gpio_intr_enable(s_ads1292r.drdy_pin)
                            : gpio_intr_disable(s_ads1292r.drdy_pin);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADS DRDY GPIO%d interrupt %s failed: %s",
                 s_ads1292r.drdy_pin, enabled ? "enable" : "disable", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool setup_drdy_interrupt(void)
{
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "ADS gpio_install_isr_service failed: %s", esp_err_to_name(err));
        return false;
    }
    /* ESP_ERR_INVALID_STATE here only means the shared service exists. BMI270
     * owns GPIO10, ADS owns GPIO11. Never uninstall the shared service. */
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGI(TAG, "ADS reuses existing GPIO ISR service (BMI270 has a separate handler)");
    }
    err = gpio_set_intr_type(s_ads1292r.drdy_pin, GPIO_INTR_NEGEDGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADS DRDY GPIO%d falling-edge setup failed: %s",
                 s_ads1292r.drdy_pin, esp_err_to_name(err));
        return false;
    }
    err = gpio_isr_handler_add(s_ads1292r.drdy_pin, drdy_isr, (void *)xTaskGetCurrentTaskHandle());
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADS DRDY GPIO%d handler registration failed: %s",
                 s_ads1292r.drdy_pin, esp_err_to_name(err));
        return false;
    }
    s_drdy_isr_ready = true;
    /* handler_add() enables the pin; hold it disabled until the start helper. */
    if (!set_drdy_interrupt_enabled(false)) {
        (void)gpio_isr_handler_remove(s_ads1292r.drdy_pin);
        s_drdy_isr_ready = false;
        return false;
    }
    ESP_LOGI(TAG, "ADS DRDY ISR registered: GPIO%d falling edge, initial level=%d; BMI270 INT1 GPIO%d independent",
             s_ads1292r.drdy_pin, gpio_get_level(s_ads1292r.drdy_pin), BMI270_INT1_IO);
    return true;
}

static void log_ads_drdy(void)
{
    int64_t now = esp_timer_get_time();
    int64_t elapsed = now - s_drdy_diag.log_us;
    if (elapsed < ADS_DRDY_LOG_MS * 1000LL) return;
    uint32_t irq = s_drdy_irq_total;
    double seconds = elapsed > 0 ? elapsed / 1000000.0 : 1.0;
    ESP_LOGI(TAG, "ADS DRDY: state=%u GPIO%d=%d START GPIO%d=%d RESET GPIO%d=%d | irq_total=%" PRIu32
             " irq_hz=%.1f spi_reads_total=%" PRIu32 " valid_total=%" PRIu32 " valid_hz=%.1f"
             " timeouts_total=%" PRIu32 " spi_errors_total=%" PRIu32
             " invalid_total=%" PRIu32 " last_status=0x%06" PRIX32,
             s_control_state, s_ads1292r.drdy_pin, gpio_get_level(s_ads1292r.drdy_pin),
             s_ads1292r.start_pin, gpio_get_level(s_ads1292r.start_pin),
             s_ads1292r.reset_pin, gpio_get_level(s_ads1292r.reset_pin),
             irq, (irq - s_drdy_diag.log_irq) / seconds, s_drdy_diag.spi_reads_total,
             s_drdy_diag.valid_total, (s_drdy_diag.valid_total - s_drdy_diag.log_valid) / seconds,
             s_drdy_diag.timeouts_total, s_drdy_diag.spi_errors_total,
             s_drdy_diag.invalid_total, s_drdy_diag.last_status);
    s_drdy_diag.log_us = now;
    s_drdy_diag.log_irq = irq;
    s_drdy_diag.log_valid = s_drdy_diag.valid_total;
}

/* This worker alone owns ADS reset, SPI, DRDY and the acquisition epoch. */
static struct {
    int64_t configure_at, next_start, last_edge, last_valid;
    uint32_t attempts, attempt_irq_base, last_accounted_irq;
    uint8_t init, id;
    bool listening;
} s_ads;

static void publish_ads(uint8_t state)
{
    board_selftest_ads(s_ads.init, s_ads.id, state, s_ads.attempts);
}

static void ads_fault(uint8_t reason)
{
    s_ads.listening = false;
    s_control_state = ADS_CONTROL_FAULT;
    gpio_set_level(RUN_STATUS_GPIO, 0);
    publish_ads(reason);
    vTaskPrioritySet(NULL, ECG_SETUP_PRIORITY);
}

static bool prepare_ads(const ads_control_config_t *config)
{
    s_control_state = ADS_CONTROL_STARTING;
    s_ads.init = CHECK_PENDING;
    s_ads.id = 0;
    s_ads.attempts = 0;
    s_ads.listening = false;
    s_ads.last_edge = s_ads.last_valid = 0;
    publish_ads(ADS_CHECK_CONFIGURING);
    vTaskPrioritySet(NULL, ECG_SETUP_PRIORITY);
    report_control();
    bool ok;
    if (s_ads1292r.spi_reg && s_ads1292r.spi_data) {
        ok = ads1292r_reconfigure(&s_ads1292r, config);
    } else {
        ok = ads1292r_init(&s_ads1292r, ADS1292R_CS_GPIO, ADS1292R_DRDY_GPIO,
                           ADS1292R_RESET_GPIO, ADS1292R_START_GPIO, SPI2_HOST);
        ads_control_config_t defaults;
        ads_control_defaults(&defaults);
        if (ok && memcmp(defaults.values, config->values, sizeof(defaults.values)) != 0) {
            ok = ads1292r_reconfigure(&s_ads1292r, config);
        }
    }
    power_shutdown_checkpoint(POWER_WORKER_ECG);
    if (ok) {
        s_ads.id = ads1292r_read_device_id(&s_ads1292r);
        ok = s_ads.id == DEVICE_ID_ADS1292R || s_ads.id == DEVICE_ID_ADS1292;
    }
    if (!ok) {
        s_ads.init = CHECK_FAIL;
        ESP_LOGE(TAG, "ADS init/config or post-config ID failed (ID=0x%02X); BLE, IMU and battery independent", s_ads.id);
        if (s_ads1292r.spi_reg) (void)ads1292r_reset_only(&s_ads1292r);
        ads_fault(ADS_CHECK_CONFIG_FAILED);
        return false;
    }

    s_ads.init = CHECK_PASS;
    g.sps = ads_control_sps(config);
    publish_ads_stats();
    if (!s_drdy_isr_ready && !setup_drdy_interrupt()) {
        ads_fault(ADS_CHECK_IRQ_FAILED);
        return false;
    }
    (void)ulTaskNotifyTake(pdTRUE, 0);
    /* The half-second delay is relative to completed ADS setup, including
     * read-back, calibration, post-config ID and DRDY handler registration. */
    s_ads.next_start = esp_timer_get_time() + ADS_START_INTERVAL_US;
    publish_ads(ADS_CHECK_SETTLING);
    ESP_LOGI(TAG, "ADS configuration verified (ID=0x%02X); first SPI START in 500 ms", s_ads.id);
    return true;
}

static void apply_control(const ads_control_command_t *command)
{
    if (command->opcode == ADS_CONTROL_QUERY) {
        emit_control(command, ADS_CONTROL_OK);
        return;
    }
    ads_control_config_t candidate;
    if (!ads_control_candidate(&s_control_config, command, &candidate)) return;
    if (command->opcode == ADS_CONTROL_SET && s_control_state != ADS_CONTROL_RUNNING &&
        !(s_control_state == ADS_CONTROL_STARTING && s_ads.init == CHECK_PASS)) {
        /* Explicit STOP/fault remains latched; a subsequent START applies the values. */
        s_control_config = candidate;
        ++s_config_revision;
        emit_control(command, ADS_CONTROL_STAGED);
        return;
    }

    s_ads.configure_at = 0; /* Manual STOP or START supersedes boot config retries. */
    s_ads.listening = false;
    bool ok = !s_drdy_isr_ready || set_drdy_interrupt_enabled(false);
    flush_data_packet();
    clear_acquisition_window();
    gpio_set_level(RUN_STATUS_GPIO, 0);
    ++s_acquisition_epoch;
    if (!ok) {
        /* Do not spin on pending GPIO notifications after an IRQ failure. */
        (void)gpio_isr_handler_remove(s_ads1292r.drdy_pin);
        s_drdy_isr_ready = false;
        if (s_ads1292r.spi_reg) (void)ads1292r_reset_only(&s_ads1292r);
        ads_fault(ADS_CHECK_IRQ_FAILED);
    } else if (command->opcode == ADS_CONTROL_STOP) {
        s_control_state = ADS_CONTROL_STOPPED;
        s_ads.init = CHECK_PENDING;
        s_ads.attempts = 0;
        publish_ads(ADS_CHECK_STOPPED);
        vTaskPrioritySet(NULL, ECG_SETUP_PRIORITY);
        /* No WREG, OFFSETCAL, RDATAC or software RESET; only hardware reset. */
        ok = !s_ads1292r.spi_reg || ads1292r_reset_only(&s_ads1292r);
        if (!ok) {
            s_ads.init = CHECK_FAIL;
            ads_fault(ADS_CHECK_CONFIG_FAILED);
        }
    } else {
        ok = prepare_ads(&candidate);
        if (ok && command->opcode == ADS_CONTROL_SET) {
            s_control_config = candidate;
            ++s_config_revision;
        }
    }
    /* Reply when configuration is ready, not after indefinite DRDY retries. */
    emit_control(command, ok ? ADS_CONTROL_OK : ADS_CONTROL_HW_ERROR);
    publish_ads_stats();
}

static void try_ads_start(uint8_t reason)
{
    if (reason == ADS_CHECK_NO_DRDY && s_ads.attempts == 1) {
        ESP_LOGW(TAG, "ADS no DRDY falling edge; retrying SPI START every 500 ms");
    }
    ++s_ads.attempts;
    s_ads.last_edge = s_ads.last_valid = 0;
    (void)ulTaskNotifyTake(pdTRUE, 0);
    if (!s_ads.listening) s_ads.last_accounted_irq = s_drdy_irq_total;
    s_ads.attempt_irq_base = s_drdy_irq_total;
    if (!set_drdy_interrupt_enabled(true)) {
        (void)gpio_isr_handler_remove(s_ads1292r.drdy_pin);
        s_drdy_isr_ready = false;
        ads_fault(ADS_CHECK_IRQ_FAILED);
        report_control();
        return;
    }
    s_ads.next_start = esp_timer_get_time() + ADS_START_INTERVAL_US;
    s_ads.listening = ads1292r_begin_stream(&s_ads1292r);
    if (!s_ads.listening) {
        if (!set_drdy_interrupt_enabled(false)) {
            (void)gpio_isr_handler_remove(s_ads1292r.drdy_pin);
            s_drdy_isr_ready = false;
            ads_fault(ADS_CHECK_IRQ_FAILED);
            report_control();
            return;
        }
        reason = ADS_CHECK_START_FAILED;
    }
    publish_ads(reason);
}

static void ads_read_frame(void)
{
    portENTER_CRITICAL(&s_drdy_lock);
    uint32_t seq = s_drdy_irq_total;
    uint64_t us = s_drdy_irq_us;
    portEXIT_CRITICAL(&s_drdy_lock);
    uint32_t pending = seq - s_ads.last_accounted_irq;
    if (pending == 0) return; /* Notification already accounted for. */
    g.missed += pending - 1;
    s_ads.last_accounted_irq = seq;
    s_ads.last_edge = us;
    ads1292r_data_t data;
    if (!ads1292r_read_data(&s_ads1292r, &data)) {
        ++s_drdy_diag.spi_errors_total;
        s_drdy_diag.last_anomaly_seq = seq;
        s_drdy_diag.last_anomaly_us = us;
        s_drdy_diag.last_anomaly_kind = 1;
        return;
    }
    ++s_drdy_diag.spi_reads_total;
    if (s_drdy_irq_total != seq) {
        /* A concurrent edge can replace the shift-register data. Never
         * attach this ambiguous SPI read to the earlier edge. */
        ++g.missed;
        s_drdy_diag.last_anomaly_seq = seq;
        s_drdy_diag.last_anomaly_us = us;
        s_drdy_diag.last_anomaly_kind = 3;
        return;
    }
    s_drdy_diag.last_status = ((uint32_t)data.raw[0] << 16) |
                             ((uint32_t)data.raw[1] << 8) | data.raw[2];
    /* ADS status = 1100 + five live lead bits + GPIO[1:0] + 13 zero bits.
     * All lead bits can legitimately be zero or one. */
    if ((s_drdy_diag.last_status & 0xF01FFF) != 0xC00000) {
        ++s_drdy_diag.invalid_total;
        s_drdy_diag.last_anomaly_seq = seq;
        s_drdy_diag.last_anomaly_us = us;
        s_drdy_diag.last_anomaly_kind = 2;
        if (s_control_state == ADS_CONTROL_STARTING) publish_ads(ADS_CHECK_BAD_FRAME);
        return;
    }

    ++s_drdy_diag.valid_total;
    s_ads.last_valid = us;
    if (s_control_state != ADS_CONTROL_RUNNING) {
        vTaskPrioritySet(NULL, ECG_TASK_PRIORITY);
        s_control_state = ADS_CONTROL_RUNNING;
        publish_ads(ADS_CHECK_RUNNING);
        report_control();
        ESP_LOGI(TAG, "ADS DRDY + valid frame confirmed (START attempts=%" PRIu32 ", status=0x%06" PRIX32 ")",
                 s_ads.attempts, s_drdy_diag.last_status);
    }
    handle_frame(data.raw, seq, us);
}

static void ecg_task(void *arg)
{
    (void)arg;
    power_shutdown_checkpoint(POWER_WORKER_ECG);
    stats_reset_window();
    s_ads.configure_at = esp_timer_get_time() + 2000000LL; /* ADS analog power-up only. */

    while (true) {
        power_shutdown_checkpoint(POWER_WORKER_ECG);
        ads_control_command_t command;
        if (s_control_queue && xQueueReceive(s_control_queue, &command, 0) == pdTRUE) {
            apply_control(&command);
        }

        int64_t now = esp_timer_get_time();
        if (s_ads.configure_at != 0 && now >= s_ads.configure_at) {
            s_ads.configure_at = 0;
            if (!prepare_ads(&s_control_config)) s_ads.configure_at = esp_timer_get_time() + ADS_INIT_RETRY_US;
            report_control();
            now = esp_timer_get_time();
        }

        /* Check a pending edge before a timeout or a retry can discard it. */
        uint32_t pending = ulTaskNotifyTake(pdTRUE, 0);
        if (pending != 0 && s_ads.listening) {
            ads_read_frame();
            now = esp_timer_get_time();
        }
        if (s_control_state == ADS_CONTROL_RUNNING && now - s_ads.last_valid >= ADS_START_INTERVAL_US) {
            bool saw_recent_drdy = now - s_ads.last_edge < ADS_START_INTERVAL_US;
            uint8_t reason = saw_recent_drdy ? ADS_CHECK_BAD_FRAME : ADS_CHECK_NO_DRDY;
            if (!saw_recent_drdy) ++s_drdy_diag.timeouts_total;
            flush_data_packet();
            clear_acquisition_window();
            ++s_acquisition_epoch;
            s_control_state = ADS_CONTROL_STARTING;
            publish_ads(reason);
            report_control();
            publish_ads_stats();
            vTaskPrioritySet(NULL, ECG_SETUP_PRIORITY);
            try_ads_start(reason);
        } else if (s_control_state == ADS_CONTROL_STARTING && s_ads.init == CHECK_PASS && now >= s_ads.next_start) {
            uint8_t reason = ADS_CHECK_WAIT_DRDY;
            if (s_ads.attempts != 0 && s_ads.listening) {
                bool saw_drdy = s_drdy_irq_total != s_ads.attempt_irq_base;
                reason = saw_drdy ? ADS_CHECK_BAD_FRAME : ADS_CHECK_NO_DRDY;
                if (!saw_drdy) ++s_drdy_diag.timeouts_total;
            }
            try_ads_start(reason);
        }

        update_run_status();
        if (g.count && now - g.first_us >= DATA_MAX_AGE_US) flush_data_packet();
        publish_ads_stats();
        if (now - g.stats_window_us >= 1000000) stats_reset_window();
        if (now - s_last_control_report_us >= BATTERY_REPORT_MS * 1000LL) report_control();
        if (s_ads.init == CHECK_PASS) log_ads_drdy();

        /* Keep polling the control mailbox even when DRDY never arrives. No
         * synthetic GPIO notification, and no SPI data read without an edge. */
        now = esp_timer_get_time();
        int64_t wait_us = 30000;
        int64_t deadline = s_control_state == ADS_CONTROL_RUNNING ? s_ads.last_valid + ADS_START_INTERVAL_US :
                           s_control_state == ADS_CONTROL_STARTING && s_ads.init == CHECK_PASS ? s_ads.next_start :
                           s_ads.configure_at;
        if (g.count && (deadline == 0 || g.first_us + DATA_MAX_AGE_US < deadline))
            deadline = g.first_us + DATA_MAX_AGE_US;
        if (deadline != 0 && deadline - now < wait_us) wait_us = deadline - now;
        if (wait_us <= 0) continue;
        uint32_t tick_us = 1000000 / configTICK_RATE_HZ;
        uint32_t n = ulTaskNotifyTake(pdTRUE, (wait_us + tick_us - 1) / tick_us);
        power_shutdown_checkpoint(POWER_WORKER_ECG);
        if (n != 0 && s_ads.listening) ads_read_frame();
    }
}

/* ------------------------------------------------------------------ */
/* Run indicator and app_main                                          */
/* ------------------------------------------------------------------ */

#if RUN_STATUS_ENABLE
static void start_run_status_gpio(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = BIT64(RUN_STATUS_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&cfg) != ESP_OK) {
        return;
    }
    gpio_set_level(RUN_STATUS_GPIO, 0);
    /* ECG task drives the indicator, so STOP cannot race a blinking task. */
}
#else
static void start_run_status_gpio(void) {}
#endif

void app_main(void)
{
    power_shutdown_init();
    power_shutdown_boot_checkpoint();
    ESP_LOGI(TAG, "ESP32-H2 integrated ECG/respiration + BMI270 firmware; BLE data, USB logs");

    ads_control_defaults(&s_control_config);
    setvbuf(stdout, NULL, _IONBF, 0);
    crc16_init_table();
    start_run_status_gpio();
    s_control_queue = xQueueCreate(8, sizeof(ads_control_command_t));
    if (!s_control_queue) ESP_LOGE(TAG, "ADS command queue unavailable; automatic acquisition still enabled");

    power_shutdown_boot_checkpoint();
    s_tx_queue = xQueueCreate(TX_QUEUE_DEPTH, sizeof(tx_item_t));

    /* Each sensor owns its bring-up/recovery. No sensor is a boot gate. */
    power_shutdown_boot_checkpoint();
    if (xTaskCreate(bmi270_task, "bmi270", BMI270_TASK_STACK_SIZE, NULL,
                    BMI270_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGW(TAG, "BMI270 task unavailable; ECG/BLE continues without IMU");
        board_selftest_imu(CHECK_FAIL, CHECK_PENDING);
    } else {
        power_shutdown_worker_started(POWER_WORKER_BMI270);
    }
    power_shutdown_boot_checkpoint();

    if (xTaskCreate(battery_task, "battery", 3072, NULL, 2, NULL) != pdPASS) {
        ESP_LOGW(TAG, "battery task unavailable; ECG still runs, voltage n/a");
        board_selftest_battery(CHECK_FAIL, CHECK_PENDING, UINT16_MAX);
    } else {
        power_shutdown_worker_started(POWER_WORKER_BATTERY);
    }
    power_shutdown_boot_checkpoint();

    BaseType_t ok = xTaskCreate(ecg_task, "ecg_task", ECG_TASK_STACK_SIZE, NULL,
                                ECG_SETUP_PRIORITY, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create ECG acquisition task");
        board_selftest_ads(CHECK_FAIL, 0, ADS_CHECK_WORKER_FAILED, 0);
    } else {
        power_shutdown_worker_started(POWER_WORKER_ECG);
    }

    power_shutdown_boot_checkpoint();
    if (ok == pdPASS && s_control_queue) ble_link_set_control_receiver(receive_control);
    if (s_tx_queue && xTaskCreate(ble_tx_task, "ble_tx", BLE_TX_STACK_SIZE, NULL,
                                  BLE_TX_TASK_PRIORITY, NULL) == pdPASS) {
        power_shutdown_worker_started(POWER_WORKER_BLE_TX);
    } else {
        ESP_LOGE(TAG, "BLE TX unavailable; sensors still run, Bluetooth advertising disabled");
        if (s_tx_queue) vQueueDelete(s_tx_queue);
        s_tx_queue = NULL;
    }
    power_shutdown_boot_complete();
    vTaskDelete(NULL);
}

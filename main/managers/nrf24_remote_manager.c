#include "managers/nrf24_remote_manager.h"
#include "sdkconfig.h"

#ifdef CONFIG_HAS_NRF24

#include "core/esp_comm_manager.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "rom/ets_sys.h"
#include "esp_random.h"
#include "esp_timer.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define NRF24_CHANNEL_COUNT 126
#define NRF24_STREAM_VERSION 1
#define NRF24_TASK_SLEEP_MS 40

#define NRF_CMD_R_REGISTER 0x00
#define NRF_CMD_W_REGISTER 0x20
#define NRF_CMD_FLUSH_TX   0xE1
#define NRF_CMD_FLUSH_RX   0xE2
#define NRF_CMD_NOP        0xFF

#define NRF_REG_CONFIG     0x00
#define NRF_REG_EN_AA      0x01
#define NRF_REG_EN_RXADDR  0x02
#define NRF_REG_SETUP_AW   0x03
#define NRF_REG_RF_CH      0x05
#define NRF_REG_RF_SETUP   0x06
#define NRF_REG_STATUS     0x07
#define NRF_REG_RX_ADDR_P0 0x0A
#define NRF_REG_RX_PW_P0   0x11
#define NRF_REG_DYNPD      0x1C
#define NRF_REG_FEATURE    0x1D
#define NRF_REG_RPD        0x09

static const char *TAG = "NRF24RemoteMgr";

static TaskHandle_t s_nrf24_task = NULL;
static volatile bool s_stop_requested = false;
static volatile bool s_paused = false;
static volatile bool s_stream_to_peer = false;

static spi_device_handle_t s_spi_dev = NULL;
static spi_host_device_t s_spi_host = SPI3_HOST;
static bool s_spi_bus_initialized_by_us = false;

static uint8_t s_levels[NRF24_CHANNEL_COUNT];
static uint8_t s_next_channel = 0;
static char s_last_error[96] = "none";

static void nrf24_hw_stop(void);

static void nrf24_set_last_error(const char *msg) {
    if (!msg || msg[0] == '\0') {
        msg = "unknown";
    }
    snprintf(s_last_error, sizeof(s_last_error), "%s", msg);
}

static bool nrf24_validate_pin_config(void) {
    const int mosi = CONFIG_NRF24_SPI_MOSI_PIN;
    const int miso = CONFIG_NRF24_SPI_MISO_PIN;
    const int sck = CONFIG_NRF24_SPI_SCK_PIN;
    const int csn = CONFIG_NRF24_CSN_PIN;
    const int ce = CONFIG_NRF24_CE_PIN;

    if (!GPIO_IS_VALID_OUTPUT_GPIO(mosi)) {
        nrf24_set_last_error("invalid MOSI pin");
        ESP_LOGE(TAG, "Invalid NRF24 MOSI pin: GPIO%d", mosi);
        return false;
    }
    if (!GPIO_IS_VALID_GPIO(miso)) {
        nrf24_set_last_error("invalid MISO pin");
        ESP_LOGE(TAG, "Invalid NRF24 MISO pin: GPIO%d", miso);
        return false;
    }
    if (!GPIO_IS_VALID_OUTPUT_GPIO(sck)) {
        nrf24_set_last_error("invalid SCK pin");
        ESP_LOGE(TAG, "Invalid NRF24 SCK pin: GPIO%d", sck);
        return false;
    }
    if (!GPIO_IS_VALID_OUTPUT_GPIO(csn)) {
        nrf24_set_last_error("invalid CSN pin");
        ESP_LOGE(TAG, "Invalid NRF24 CSN pin: GPIO%d", csn);
        return false;
    }
    if (!GPIO_IS_VALID_OUTPUT_GPIO(ce)) {
        nrf24_set_last_error("invalid CE pin");
        ESP_LOGE(TAG, "Invalid NRF24 CE pin: GPIO%d", ce);
        return false;
    }

    if (mosi == miso || mosi == sck || mosi == csn || mosi == ce ||
        miso == sck || miso == csn || miso == ce ||
        sck == csn || sck == ce || csn == ce) {
        nrf24_set_last_error("pin conflict");
        ESP_LOGE(TAG, "NRF24 pin conflict detected (pins must be unique)");
        return false;
    }

    return true;
}

static inline spi_host_device_t nrf24_spi_host_from_config(void) {
#if defined(SPI3_HOST)
    if (CONFIG_NRF24_SPI_HOST == 2) {
        return SPI2_HOST;
    }
    return SPI3_HOST;
#else
    return SPI2_HOST;
#endif
}

static esp_err_t nrf24_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    if (!s_spi_dev || !tx || len == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (uint32_t)(len * 8);
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_polling_transmit(s_spi_dev, &t);
}

static esp_err_t nrf24_write_reg(uint8_t reg, uint8_t value) {
    uint8_t tx[2] = { (uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1F)), value };
    uint8_t rx[2] = {0};
    return nrf24_spi_transfer(tx, rx, sizeof(tx));
}

static esp_err_t nrf24_read_reg(uint8_t reg, uint8_t *value) {
    if (!value) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t tx[2] = { (uint8_t)(NRF_CMD_R_REGISTER | (reg & 0x1F)), NRF_CMD_NOP };
    uint8_t rx[2] = {0};
    esp_err_t err = nrf24_spi_transfer(tx, rx, sizeof(tx));
    if (err == ESP_OK) {
        *value = rx[1];
    }
    return err;
}

static esp_err_t nrf24_write_reg_buf(uint8_t reg, const uint8_t *buf, size_t len) {
    if (!buf || len == 0 || len > 5) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t tx[6] = {0};
    uint8_t rx[6] = {0};
    tx[0] = (uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1F));
    memcpy(&tx[1], buf, len);
    return nrf24_spi_transfer(tx, rx, len + 1);
}

static esp_err_t nrf24_cmd(uint8_t cmd) {
    uint8_t tx[1] = { cmd };
    uint8_t rx[1] = {0};
    return nrf24_spi_transfer(tx, rx, sizeof(tx));
}

static esp_err_t nrf24_set_channel(uint8_t channel) {
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);
    esp_err_t err = nrf24_write_reg(NRF_REG_RF_CH, (uint8_t)(channel & 0x7F));
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 1);
    return err;
}

static esp_err_t nrf24_hw_start(void) {
    s_spi_host = nrf24_spi_host_from_config();

    ESP_LOGI(TAG,
             "NRF24 init SPI%d MOSI=%d MISO=%d SCK=%d CSN=%d CE=%d",
             (int)s_spi_host,
             CONFIG_NRF24_SPI_MOSI_PIN,
             CONFIG_NRF24_SPI_MISO_PIN,
             CONFIG_NRF24_SPI_SCK_PIN,
             CONFIG_NRF24_CSN_PIN,
             CONFIG_NRF24_CE_PIN);

    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << CONFIG_NRF24_CE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CE gpio_config failed: %s", esp_err_to_name(err));
        return err;
    }
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = CONFIG_NRF24_SPI_MOSI_PIN,
        .miso_io_num = CONFIG_NRF24_SPI_MISO_PIN,
        .sclk_io_num = CONFIG_NRF24_SPI_SCK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };

    err = spi_bus_initialize(s_spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err == ESP_OK) {
        s_spi_bus_initialized_by_us = true;
    } else if (err == ESP_ERR_INVALID_STATE) {
        s_spi_bus_initialized_by_us = false;
        err = ESP_OK;
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = CONFIG_NRF24_SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = CONFIG_NRF24_CSN_PIN,
        .queue_size = 1,
    };

    err = spi_bus_add_device(s_spi_host, &dev_cfg, &s_spi_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        if (s_spi_bus_initialized_by_us) {
            spi_bus_free(s_spi_host);
            s_spi_bus_initialized_by_us = false;
        }
        s_spi_dev = NULL;
        return err;
    }

    uint8_t rx_addr[5] = { 0xE7, 0xE7, 0xE7, 0xE7, 0xE7 };

    err = nrf24_write_reg(NRF_REG_EN_AA, 0x00);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_EN_RXADDR, 0x01);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_SETUP_AW, 0x03);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_RF_SETUP, 0x07);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_RX_PW_P0, 0x00);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_DYNPD, 0x00);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_FEATURE, 0x00);
    if (err == ESP_OK) err = nrf24_write_reg_buf(NRF_REG_RX_ADDR_P0, rx_addr, sizeof(rx_addr));
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_STATUS, 0x70);
    if (err == ESP_OK) err = nrf24_cmd(NRF_CMD_FLUSH_RX);
    if (err == ESP_OK) err = nrf24_cmd(NRF_CMD_FLUSH_TX);
    if (err == ESP_OK) err = nrf24_write_reg(NRF_REG_CONFIG, 0x03);
    if (err == ESP_OK) err = nrf24_set_channel(0);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NRF24 init sequence failed: %s", esp_err_to_name(err));
        nrf24_hw_stop();
        return err;
    }

    ets_delay_us(2000);
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 1);
    return ESP_OK;
}

static void nrf24_hw_stop(void) {
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);

    if (s_spi_dev) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
    }

    if (s_spi_bus_initialized_by_us) {
        spi_bus_free(s_spi_host);
        s_spi_bus_initialized_by_us = false;
    }
}

static void nrf24_stream_chunk(uint8_t cursor, uint8_t start_ch, uint8_t count) {
    if (!s_stream_to_peer || !esp_comm_manager_is_connected() || count == 0) {
        return;
    }

    uint8_t pkt[4 + 32] = {0};
    if (count > 32) count = 32;
    pkt[0] = NRF24_STREAM_VERSION;
    pkt[1] = cursor;
    pkt[2] = start_ch;
    pkt[3] = count;

    for (uint8_t i = 0; i < count; i++) {
        uint8_t ch = (uint8_t)((start_ch + i) % NRF24_CHANNEL_COUNT);
        pkt[4 + i] = s_levels[ch];
    }

    (void)esp_comm_manager_send_stream(COMM_STREAM_CHANNEL_NRF24, pkt, (size_t)(4 + count));
}

static void nrf24_scan_task(void *arg) {
    (void)arg;

    memset(s_levels, 0, sizeof(s_levels));
    s_next_channel = 0;
    int emit_accum = 0; /* added: paces the serial spectrum output below */

    if (nrf24_hw_start() != ESP_OK) {
        nrf24_set_last_error("hw init failed");
        if (s_stream_to_peer && esp_comm_manager_is_connected()) {
            esp_comm_manager_send_command("nrf24", "state error");
        }
        s_nrf24_task = NULL;
        vTaskDeleteWithCaps(NULL);
        return;
    }

    while (!s_stop_requested) {
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        int samples_per_channel = CONFIG_NRF24_ANALYZER_SAMPLES_PER_CHANNEL;
        int channels_per_tick = CONFIG_NRF24_ANALYZER_CHANNELS_PER_TICK;
        int settle_us = CONFIG_NRF24_ANALYZER_SETTLE_US;

        if (samples_per_channel < 1) samples_per_channel = 1;
        if (channels_per_tick < 1) channels_per_tick = 1;
        if (channels_per_tick > 32) channels_per_tick = 32;
        if (settle_us < 130) settle_us = 130;

        uint8_t start_ch = s_next_channel;

        for (int i = 0; i < channels_per_tick; ++i) {
            uint8_t ch = s_next_channel;
            s_next_channel = (uint8_t)((s_next_channel + 1) % NRF24_CHANNEL_COUNT);

            int hits = 0;
            for (int s = 0; s < samples_per_channel; ++s) {
                if (nrf24_set_channel(ch) != ESP_OK) {
                    continue;
                }

                ets_delay_us((uint32_t)settle_us);

                uint8_t rpd = 0;
                if (nrf24_read_reg(NRF_REG_RPD, &rpd) == ESP_OK && (rpd & 0x01)) {
                    hits++;
                }
            }

            uint8_t raw_level = (uint8_t)((hits * 100) / samples_per_channel);
            /* Heavier smoothing than a plain 3:1 EMA — RPD is a 1-bit carrier
             * detect, not analog RSSI, so raw_level is coarsely quantized and a
             * single noisy sample can otherwise swing the streamed value by 25%
             * in one chunk. The receive side applies no further smoothing, so
             * jitter here goes straight to the peer's graph unfiltered. */
            s_levels[ch] = (uint8_t)((s_levels[ch] * 5 + raw_level) / 6);
        }

        nrf24_stream_chunk(s_next_channel, start_ch, (uint8_t)channels_per_tick);

        /* --- added: emit the full 2.4GHz spectrum to the serial console so a
         * host (our USB/Web-Serial dashboard) can read it without a GhostLink
         * peer. One line per full channel sweep: NRF_SPEC:<l0>,<l1>,...,<l125>
         * where each level is 0..100 (per-channel carrier-detect activity). */
        emit_accum += channels_per_tick;
        if (emit_accum >= NRF24_CHANNEL_COUNT) {
            emit_accum = 0;
            char line[4 * NRF24_CHANNEL_COUNT + 16];
            int n = snprintf(line, sizeof(line), "NRF_SPEC:");
            for (int c = 0; c < NRF24_CHANNEL_COUNT && n < (int)sizeof(line) - 5; c++) {
                n += snprintf(line + n, sizeof(line) - n, "%u%s",
                              (unsigned)s_levels[c],
                              (c < NRF24_CHANNEL_COUNT - 1) ? "," : "");
            }
            printf("%s\n", line);
        }
        /* --- end added --- */

        vTaskDelay(pdMS_TO_TICKS(NRF24_TASK_SLEEP_MS));
    }

    nrf24_hw_stop();

    if (s_stream_to_peer && esp_comm_manager_is_connected()) {
        esp_comm_manager_send_command("nrf24", "state stopped");
    }

    s_nrf24_task = NULL;
    vTaskDeleteWithCaps(NULL);
}

bool nrf24_remote_manager_start(bool stream_to_peer) {
    s_stream_to_peer = stream_to_peer;
    s_stop_requested = false;
    s_paused = false;

    if (s_nrf24_task) {
        nrf24_set_last_error("none");
        return true;
    }

    if (!nrf24_validate_pin_config()) {
        return false;
    }

    const uint32_t stack_size = 4096;
    BaseType_t ok = xTaskCreateWithCaps(nrf24_scan_task, "nrf24_scan", stack_size, NULL, 5, &s_nrf24_task,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ok != pdPASS) {
        ok = xTaskCreateWithCaps(nrf24_scan_task, "nrf24_scan", stack_size, NULL, 5, &s_nrf24_task,
                                 MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (ok != pdPASS) {
        nrf24_set_last_error("task create failed");
        return false;
    }

    nrf24_set_last_error("none");
    return true;
}

void nrf24_remote_manager_stop(void) {
    s_stop_requested = true;
}

void nrf24_remote_manager_set_paused(bool paused) {
    s_paused = paused;
}

bool nrf24_remote_manager_is_running(void) {
    return s_nrf24_task != NULL;
}

bool nrf24_remote_manager_is_paused(void) {
    return s_paused;
}

const char *nrf24_remote_manager_get_last_error(void) {
    return s_last_error;
}

/* ===================== nRF24 JAMMER (const-carrier + channel hop) =====================
 * Ported from Bruce (pr3y/Bruce nrf_jammer.cpp; credits @smoochiee Ble-jammer).
 * Puts the nRF24 into continuous unmodulated carrier TX at max PA and rapidly hops
 * across a target channel set, flooding that slice of 2.4GHz (DoS). Transmit-only.
 * A hardware safety timeout auto-stops it. Operating a jammer on real spectrum is
 * illegal in most jurisdictions — intended for bench / shielded testing only. */

typedef struct { const char *name; const uint8_t *ch; uint8_t count; } nrf24_jam_target_t;

static const uint8_t JAM_WIFI[]   = {2,7,12,17,22,27,32,37,42,47,52,57,62,67,72,77};
static const uint8_t JAM_BLE[]    = {2,3,4,25,26,27,37,38,39,79,80,81};
static const uint8_t JAM_BT[]     = {2,4,6,8,10,12,14,16,18,20,22,24,26,28,30,32,34,36,38,40,
                                     42,44,46,48,50,52,54,56,58,60,62,64,66,68,70,72,74,76,78,80};
static const uint8_t JAM_ZIGBEE[] = {4,5,6,9,10,11,14,15,16,19,20,21,24,25,26,29,30,31,34,35,36,
                                     39,40,41,44,45,46,49,50,51,54,55,56,59,60,61,64,65,66,69,70,71,
                                     74,75,76,79,80,81};
static const uint8_t JAM_USB[]    = {32,34,36,38,40,42,44,46,48,50,52,54,56,58,60,62,64,66,68,70};
static const uint8_t JAM_RC[]     = {1,3,5,7,9,11,13,15,17,19,21,23,25,27,29,31,33,35,37,39};
static const uint8_t JAM_VIDEO[]  = {60,62,64,66,68,70,72,74,76,78,80,82,84,86,88,90,92,94,96,98,
                                     100,102,104,106,108,110,112,114,116,118,120,122,124};
static uint8_t JAM_FULL[125];

static const nrf24_jam_target_t JAM_TARGETS[] = {
    {"wifi",   JAM_WIFI,   sizeof(JAM_WIFI)},
    {"ble",    JAM_BLE,    sizeof(JAM_BLE)},
    {"bt",     JAM_BT,     sizeof(JAM_BT)},
    {"zigbee", JAM_ZIGBEE, sizeof(JAM_ZIGBEE)},
    {"usb",    JAM_USB,    sizeof(JAM_USB)},
    {"rc",     JAM_RC,     sizeof(JAM_RC)},
    {"video",  JAM_VIDEO,  sizeof(JAM_VIDEO)},
    {"full",   JAM_FULL,   sizeof(JAM_FULL)},
};
#define JAM_TARGET_COUNT (sizeof(JAM_TARGETS) / sizeof(JAM_TARGETS[0]))

#ifndef NRF24_JAM_SAFETY_MS
#define NRF24_JAM_SAFETY_MS 60000
#endif
#ifndef NRF24_JAM_DWELL_US
#define NRF24_JAM_DWELL_US 120
#endif

static TaskHandle_t s_jam_task = NULL;
static volatile bool s_jam_stop = false;
static int s_jam_mode = 0;
static bool s_jam_fhss = false;

static void nrf24_jam_arm(void) {
    /* constant-carrier TX, max power, 2Mbps (widest occupied bandwidth) */
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);
    nrf24_write_reg(NRF_REG_EN_AA, 0x00);
    nrf24_write_reg(NRF_REG_CONFIG, 0x02);   /* PWR_UP, PRIM_TX, CRC off */
    nrf24_write_reg(NRF_REG_RF_SETUP, 0x9E); /* CONT_WAVE|PLL_LOCK|RF_DR_HIGH|PA_MAX */
    nrf24_cmd(NRF_CMD_FLUSH_TX);
    ets_delay_us(300);
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 1); /* carrier ON */
}

static void nrf24_jam_task(void *arg) {
    (void)arg;
    for (int i = 0; i < (int)sizeof(JAM_FULL); i++) JAM_FULL[i] = (uint8_t)i;

    if (nrf24_hw_start() != ESP_OK) {
        nrf24_set_last_error("hw init failed");
        s_jam_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    nrf24_jam_arm();

    const nrf24_jam_target_t *t = &JAM_TARGETS[s_jam_mode];
    uint32_t start_ms = (uint32_t)(esp_timer_get_time() / 1000);
    int idx = 0;

    while (!s_jam_stop) {
        if (((uint32_t)(esp_timer_get_time() / 1000) - start_ms) >= NRF24_JAM_SAFETY_MS) {
            break; /* hardware safety auto-stop */
        }
        uint8_t ch = s_jam_fhss ? t->ch[esp_random() % t->count] : t->ch[idx];
        idx = (idx + 1) % t->count;
        nrf24_set_channel(ch);
        ets_delay_us(NRF24_JAM_DWELL_US);
    }

    /* restore RX/analyzer-friendly state and release the radio */
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);
    nrf24_write_reg(NRF_REG_RF_SETUP, 0x07);
    nrf24_write_reg(NRF_REG_CONFIG, 0x03);
    nrf24_hw_stop();

    s_jam_stop = false;
    s_jam_task = NULL;
    vTaskDelete(NULL);
}

bool nrf24_remote_manager_jam_start(int mode, bool fhss) {
    if (s_jam_task || s_nrf24_task) {
        nrf24_set_last_error("busy (analyzer or jammer already running)");
        return false;
    }
    if (!nrf24_validate_pin_config()) return false;
    if (mode < 0 || mode >= (int)JAM_TARGET_COUNT) mode = 0;
    s_jam_mode = mode;
    s_jam_fhss = fhss;
    s_jam_stop = false;
    BaseType_t ok = xTaskCreate(nrf24_jam_task, "nrf24_jam", 3072, NULL, 6, &s_jam_task);
    if (ok != pdPASS) {
        nrf24_set_last_error("task create failed");
        return false;
    }
    nrf24_set_last_error("none");
    return true;
}

void nrf24_remote_manager_jam_stop(void) { s_jam_stop = true; }
bool nrf24_remote_manager_jam_is_running(void) { return s_jam_task != NULL; }
int nrf24_remote_manager_jam_mode_count(void) { return (int)JAM_TARGET_COUNT; }

const char *nrf24_remote_manager_jam_mode_name(int i) {
    if (i < 0 || i >= (int)JAM_TARGET_COUNT) return "?";
    return JAM_TARGETS[i].name;
}

int nrf24_remote_manager_jam_mode_from_name(const char *name) {
    if (!name) return -1;
    for (int i = 0; i < (int)JAM_TARGET_COUNT; i++) {
        if (strcmp(name, JAM_TARGETS[i].name) == 0) return i;
    }
    return -1;
}

/* ===================== MouseJack SCANNER (detection only) =====================
 * Ported from Bruce (pr3y/Bruce nrf_mousejack.cpp) — the SCAN/fingerprint half only.
 * Promiscuous RX (2-byte pseudo-address, CRC off, 2Mbps), sweeps channels 2..84,
 * reconstructs Enhanced ShockBurst frames, verifies CRC16-CCITT, and fingerprints
 * Logitech / Microsoft wireless HID dongles using the known weak/unencrypted
 * protocol. Reports which devices are present and MouseJack-vulnerable. NO keystroke
 * injection is implemented here by design — passive audit only. Found devices emit:
 *   MJ_DEV:<AA:BB:CC:DD:EE>,<Type>,<channel> */

#define NRF_CMD_R_RX_PAYLOAD 0x61
#define NRF_REG_FIFO_STATUS  0x17
#define NRF_REG_SETUP_RETR   0x04
#define NRF_REG_RX_ADDR_P1   0x0B
#ifndef NRF24_MJ_DWELL_US
#define NRF24_MJ_DWELL_US 120
#endif
#ifndef NRF24_MJ_TRIES
#define NRF24_MJ_TRIES 2
#endif
#define NRF24_MJ_MAX 16

typedef struct { uint8_t addr[5]; uint8_t type; uint8_t ch; bool active; } mj_found_t;
static mj_found_t s_mj_found[NRF24_MJ_MAX];
static int s_mj_count = 0;
static TaskHandle_t s_mj_task = NULL;
static volatile bool s_mj_stop = false;
static int s_mj_duration_ms = 0;

static const char *mj_type_str(uint8_t t) {
    return t == 1 ? "Microsoft" : t == 2 ? "MS-enc" : t == 3 ? "Logitech" : "?";
}

static bool nrf24_rx_available(void) {
    uint8_t fifo = 0;
    if (nrf24_read_reg(NRF_REG_FIFO_STATUS, &fifo) != ESP_OK) return false;
    return !(fifo & 0x01); /* RX_EMPTY = bit0 */
}

static esp_err_t nrf24_read_rx_payload(uint8_t *buf, size_t len) {
    uint8_t tx[1 + 32];
    uint8_t rx[1 + 32];
    if (len > 32) len = 32;
    memset(tx, 0xFF, sizeof(tx));
    tx[0] = NRF_CMD_R_RX_PAYLOAD;
    esp_err_t e = nrf24_spi_transfer(tx, rx, 1 + len);
    if (e == ESP_OK) memcpy(buf, rx + 1, len);
    return e;
}

static void nrf24_mj_promisc_setup(void) {
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);
    nrf24_write_reg(NRF_REG_EN_AA, 0x00);        /* no auto-ack */
    nrf24_write_reg(NRF_REG_SETUP_AW, 0x00);     /* 2-byte pseudo-address (promisc hack) */
    nrf24_write_reg(NRF_REG_SETUP_RETR, 0x00);   /* no retransmit */
    nrf24_write_reg(NRF_REG_RF_SETUP, 0x0E);     /* 2Mbps, PA max */
    nrf24_write_reg(NRF_REG_EN_RXADDR, 0x3F);    /* enable all 6 pipes */
    uint8_t p0[2] = {0x55, 0x55};
    uint8_t p1[2] = {0xAA, 0xAA};
    nrf24_write_reg_buf(NRF_REG_RX_ADDR_P0, p0, 2);
    nrf24_write_reg_buf(NRF_REG_RX_ADDR_P1, p1, 2);
    nrf24_write_reg(0x0C, 0xA0);
    nrf24_write_reg(0x0D, 0xAB);
    nrf24_write_reg(0x0E, 0xAC);
    nrf24_write_reg(0x0F, 0xAD);
    for (uint8_t r = 0x11; r <= 0x16; r++) nrf24_write_reg(r, 32); /* RX_PW_P0..P5 = 32 */
    nrf24_write_reg(NRF_REG_CONFIG, 0x03);       /* PWR_UP, PRIM_RX, CRC off */
    nrf24_cmd(NRF_CMD_FLUSH_RX);
    nrf24_cmd(NRF_CMD_FLUSH_TX);
    nrf24_write_reg(NRF_REG_STATUS, 0x70);
    ets_delay_us(1500);
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 1);
}

static uint16_t nrf24_mj_crc(uint16_t crc, uint8_t byte, uint8_t bits) {
    crc ^= ((uint16_t)byte << 8);
    while (bits--) {
        if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
        else crc <<= 1;
    }
    return crc;
}

static void nrf24_mj_add(const uint8_t *addr, uint8_t ch, uint8_t type) {
    for (int i = 0; i < s_mj_count; i++) {
        if (s_mj_found[i].active && memcmp(s_mj_found[i].addr, addr, 5) == 0) {
            s_mj_found[i].ch = ch;
            return;
        }
    }
    if (s_mj_count >= NRF24_MJ_MAX) return;
    int i = s_mj_count++;
    memcpy(s_mj_found[i].addr, addr, 5);
    s_mj_found[i].type = type;
    s_mj_found[i].ch = ch;
    s_mj_found[i].active = true;
    printf("MJ_DEV:%02X:%02X:%02X:%02X:%02X,%s,%u\n",
           addr[0], addr[1], addr[2], addr[3], addr[4], mj_type_str(type), ch);
}

static void nrf24_mj_fp_payload(const uint8_t *p, uint8_t size, const uint8_t *addr, uint8_t ch) {
    if (size == 19) {
        if (p[0] == 0x08 && p[6] == 0x40) { nrf24_mj_add(addr, ch, 1); return; }
        if (p[0] == 0x0A) { nrf24_mj_add(addr, ch, 2); return; }
    }
    if (p[0] == 0x00) {
        bool lg = false;
        if (size == 10 && (p[1] == 0xC2 || p[1] == 0x4F)) lg = true;
        if (size == 22 && p[1] == 0xD3) lg = true;
        if (size == 5 && p[1] == 0x40) lg = true;
        if (lg) { nrf24_mj_add(addr, ch, 3); return; }
    }
}

static void nrf24_mj_fingerprint(const uint8_t *rawBuf, uint8_t size, uint8_t ch) {
    if (size < 10) return;
    uint8_t buf[37];
    if (size > 37) size = 37;
    for (int offset = 0; offset < 2; offset++) {
        memcpy(buf, rawBuf, size);
        if (offset == 1) {
            for (int x = size - 1; x >= 0; x--) {
                if (x > 0) buf[x] = (buf[x - 1] << 7) | (buf[x] >> 1);
                else buf[x] = buf[x] >> 1;
            }
        }
        uint8_t plen = buf[5] >> 2;
        if (plen == 0 || plen > (size - 9)) continue;
        uint16_t crcGiven = ((uint16_t)buf[6 + plen] << 9) | ((uint16_t)buf[7 + plen] << 1);
        crcGiven = (crcGiven << 8) | (crcGiven >> 8);
        if (buf[8 + plen] & 0x80) crcGiven |= 0x0100;
        uint16_t crcCalc = 0xFFFF;
        for (int x = 0; x < 6 + plen; x++) crcCalc = nrf24_mj_crc(crcCalc, buf[x], 8);
        crcCalc = nrf24_mj_crc(crcCalc, buf[6 + plen] & 0x80, 1);
        crcCalc = (crcCalc << 8) | (crcCalc >> 8);
        if (crcCalc != crcGiven) continue;
        uint8_t addr[5];
        memcpy(addr, buf, 5);
        uint8_t pay[32];
        for (int x = 0; x < plen; x++) pay[x] = ((buf[6 + x] << 1) & 0xFF) | (buf[7 + x] >> 7);
        nrf24_mj_fp_payload(pay, plen, addr, ch);
        return;
    }
}

static void nrf24_mj_task(void *arg) {
    (void)arg;
    s_mj_count = 0;
    memset(s_mj_found, 0, sizeof(s_mj_found));

    if (nrf24_hw_start() != ESP_OK) {
        nrf24_set_last_error("hw init failed");
        s_mj_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    nrf24_mj_promisc_setup();

    uint32_t start_ms = (uint32_t)(esp_timer_get_time() / 1000);
    printf("MJ_SCAN:start\n");

    while (!s_mj_stop) {
        if (s_mj_duration_ms > 0 &&
            ((uint32_t)(esp_timer_get_time() / 1000) - start_ms) >= (uint32_t)s_mj_duration_ms) {
            break;
        }
        for (uint8_t ch = 2; ch <= 84 && !s_mj_stop; ch++) {
            nrf24_set_channel(ch);
            for (int tries = 0; tries < NRF24_MJ_TRIES; tries++) {
                ets_delay_us(NRF24_MJ_DWELL_US);
                if (nrf24_rx_available()) {
                    uint8_t rxBuf[32];
                    if (nrf24_read_rx_payload(rxBuf, 32) == ESP_OK) {
                        nrf24_mj_fingerprint(rxBuf, 32, ch);
                    }
                }
            }
            vTaskDelay(1);
        }
    }

    printf("MJ_SCAN:done %d device(s)\n", s_mj_count);
    gpio_set_level((gpio_num_t)CONFIG_NRF24_CE_PIN, 0);
    nrf24_hw_stop();
    s_mj_stop = false;
    s_mj_task = NULL;
    vTaskDelete(NULL);
}

bool nrf24_remote_manager_mj_start(int duration_sec) {
    if (s_mj_task || s_nrf24_task || s_jam_task) {
        nrf24_set_last_error("busy (nRF already in use)");
        return false;
    }
    if (!nrf24_validate_pin_config()) return false;
    s_mj_duration_ms = (duration_sec > 0) ? duration_sec * 1000 : 0;
    s_mj_stop = false;
    BaseType_t ok = xTaskCreate(nrf24_mj_task, "nrf24_mj", 4096, NULL, 5, &s_mj_task);
    if (ok != pdPASS) {
        nrf24_set_last_error("task create failed");
        return false;
    }
    nrf24_set_last_error("none");
    return true;
}

void nrf24_remote_manager_mj_stop(void) { s_mj_stop = true; }
bool nrf24_remote_manager_mj_is_running(void) { return s_mj_task != NULL; }

void nrf24_remote_manager_mj_list(void) {
    printf("MJ_LIST:%d\n", s_mj_count);
    for (int i = 0; i < s_mj_count; i++) {
        if (!s_mj_found[i].active) continue;
        printf("MJ_DEV:%02X:%02X:%02X:%02X:%02X,%s,%u\n",
               s_mj_found[i].addr[0], s_mj_found[i].addr[1], s_mj_found[i].addr[2],
               s_mj_found[i].addr[3], s_mj_found[i].addr[4],
               mj_type_str(s_mj_found[i].type), s_mj_found[i].ch);
    }
}

#else

bool nrf24_remote_manager_start(bool stream_to_peer) {
    (void)stream_to_peer;
    return false;
}

void nrf24_remote_manager_stop(void) {}
void nrf24_remote_manager_set_paused(bool paused) { (void)paused; }
bool nrf24_remote_manager_is_running(void) { return false; }
bool nrf24_remote_manager_is_paused(void) { return false; }
const char *nrf24_remote_manager_get_last_error(void) { return "built without CONFIG_HAS_NRF24"; }

bool nrf24_remote_manager_jam_start(int mode, bool fhss) { (void)mode; (void)fhss; return false; }
void nrf24_remote_manager_jam_stop(void) {}
bool nrf24_remote_manager_jam_is_running(void) { return false; }
int nrf24_remote_manager_jam_mode_count(void) { return 0; }
const char *nrf24_remote_manager_jam_mode_name(int i) { (void)i; return "?"; }
int nrf24_remote_manager_jam_mode_from_name(const char *name) { (void)name; return -1; }

bool nrf24_remote_manager_mj_start(int duration_sec) { (void)duration_sec; return false; }
void nrf24_remote_manager_mj_stop(void) {}
bool nrf24_remote_manager_mj_is_running(void) { return false; }
void nrf24_remote_manager_mj_list(void) {}

#endif

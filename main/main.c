#include <stdbool.h>
#include <stdint.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "easy_gpio.h"
#include "driver/ledc.h"
#include "lora.h"

#if CONFIG_FREERTOS_HZ < 1000
#error "Atur CONFIG_FREERTOS_HZ=1000 untuk firmware CAKSA"
#endif

typedef enum {
    NODE_MAIN   = 1,
    NODE_PANTRY = 2,
    NODE_ICE    = 3,
    NODE_OVEN   = 4,
    NODE_DRONE  = 5
} node_id_t;

static const uint8_t s_node_id = NODE_DRONE;

#define DRONE_UNIT_ID             1
#define PKT_LEN                   3
#define SLOT_COUNT                6

#define PIN_LORA_SCK              4
#define PIN_LORA_MISO             5
#define PIN_LORA_MOSI             6
#define PIN_LORA_NSS              7
#define PIN_LORA_RST              2
#define PIN_LORA_DIO0             8

#define PIN_SERVO_1               0
#define PIN_SERVO_2               21
#define PIN_SERVO_3               20
#define PIN_SERVO_4               10
#define PIN_SERVO_5               3
#define PIN_SERVO_6               1

#define DRONE_ACTUATOR_MODE       1
#define DRONE_GROUND_TEST_ONLY    1
#define SERVO_MIN_US              450
#define SERVO_MAX_US              2500
#define SERVO_STARTUP_GAP_MS      250
#define SERVO_DROP_HOLD_MS        1000
#define SERVO_PWM_HZ              50
#define SERVO_PWM_BITS            14

#define MAIN_FRESH_MS             2000
#define PANTRY_FRESH_MS           2000
#define STATUS_INTERVAL_MS        5000
#define TX_ERROR_LOG_MS          10000
#define SERVO_TASK_POLL_MS        5
#define LORA_FREQ_HZ              433000000UL
#define LORA_TX_POWER_MW          50.0f

#define CMD_NONE                  0
#define CMD_MAIN1                 1
#define CMD_MAIN2                 2
#define CMD_SW_DRONE              5
#define CMD_SW_CAM                6
#define CMD_RESET_PRS             7
#define CMD_DROP_ALL1             8
#define CMD_DROP_ALL2             9
#define CMD_BATCH_2               10
#define CMD_BATCH_3               11
#define CMD_BATCH_4               12
#define CMD_BATCH_5               13
#define CMD_BATCH_6               14

#define PAYLOAD_EMPTY             0
#define PAYLOAD_RED               1
#define PAYLOAD_GREEN             2
#define PAYLOAD_BALL              3
#define PAYLOAD_CUBE              4
#define PAYLOAD_FAMILY_PANTRY     1
#define PAYLOAD_FAMILY_ICE_OVEN   2

#if DRONE_ACTUATOR_MODE && !DRONE_GROUND_TEST_ONLY
#error "Aktuator fisik V5.4 hanya untuk uji meja tanpa payload, linkage, propeller dan ESC aktif"
#endif

#if DRONE_ACTUATOR_MODE && !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#error "GPIO20/21 servo membutuhkan konsol USB Serial JTAG dan UART0 nonaktif"
#endif

_Static_assert(PKT_LEN == 3, "Panjang paket LoRa harus 3 byte");
_Static_assert(DRONE_UNIT_ID >= 1 && DRONE_UNIT_ID <= 3, "ID Drone tidak valid");
_Static_assert(SLOT_COUNT == 6, "Protokol trial memakai enam slot");

static const char *TAG = "DRONE";

/* Trial stabilisasi ring 1->2->5->1 (SF7, BW 250K, Explicit Header, 50 mW).
 * Semua node memakai format 3 byte yang sama. */
#define RING_DIAG_ONLY        0
#define RING_GUARD_MS         4U
#define RING_TX_TIMEOUT_MS   35U

typedef struct {
    uint32_t rx, accepted, last_ms, max_gap_ms;
    int16_t rssi;
    float snr;
} ring_diag_peer_t;

static portMUX_TYPE s_diag_mux = portMUX_INITIALIZER_UNLOCKED;
static ring_diag_peer_t s_diag_peer[6];
static uint32_t s_diag_crc, s_diag_len, s_diag_other;
static uint32_t s_diag_tx_ok, s_diag_tx_fail, s_diag_tx_last_us, s_diag_tx_max_us;

static bool diag_rx(const lora_packet_t *p)
{
    bool ok = false;
    portENTER_CRITICAL(&s_diag_mux);
    if (!p->crc_ok) s_diag_crc++;
    else if (p->len != 3) s_diag_len++;
    else if (p->data[0] < 1 || p->data[0] > 5) s_diag_other++;
    else {
        ring_diag_peer_t *d = &s_diag_peer[p->data[0]];
        d->rx++;
        d->rssi = p->rssi;
        d->snr = p->snr;
        ok = true;
    }
    portEXIT_CRITICAL(&s_diag_mux);
    return ok;
}

static void diag_accept(uint8_t id)
{
    if (id < 1 || id > 5) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_diag_mux);
    ring_diag_peer_t *d = &s_diag_peer[id];
    if (d->accepted) {
        uint32_t gap = now - d->last_ms;
        if (gap > d->max_gap_ms) d->max_gap_ms = gap;
    }
    d->accepted++;
    d->last_ms = now;
    portEXIT_CRITICAL(&s_diag_mux);
}

static esp_err_t ring_send(lora_t *radio, const uint8_t *pkt, size_t len)
{
    /* Dipanggil dari drop_task (bukan on_rx) agar task RX LoRa tidak terblokir saat guard/TX. */
    if (RING_GUARD_MS) vTaskDelay(pdMS_TO_TICKS(RING_GUARD_MS) + 1);
    int64_t start = esp_timer_get_time();
    esp_err_t err = lora_send(radio, pkt, len, RING_TX_TIMEOUT_MS);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);
    portENTER_CRITICAL(&s_diag_mux);
    if (err == ESP_OK) s_diag_tx_ok++;
    else s_diag_tx_fail++;
    s_diag_tx_last_us = elapsed;
    if (elapsed > s_diag_tx_max_us) s_diag_tx_max_us = elapsed;
    portEXIT_CRITICAL(&s_diag_mux);
    return err;
}

static void diag_report(uint8_t self)
{
    ring_diag_peer_t peer[6];
    uint32_t crc, len, other, txok, txfail, txlast, txmax;
    portENTER_CRITICAL(&s_diag_mux);
    for (int i = 0; i < 6; i++) peer[i] = s_diag_peer[i];
    crc = s_diag_crc;
    len = s_diag_len;
    other = s_diag_other;
    txok = s_diag_tx_ok;
    txfail = s_diag_tx_fail;
    txlast = s_diag_tx_last_us;
    txmax = s_diag_tx_max_us;
    portEXIT_CRITICAL(&s_diag_mux);

    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    ESP_LOGI(TAG, "RADIO: tx_ok=%lu tx_fail=%lu tx_last=%lu us tx_max=%lu us crc=%lu bad_len=%lu other=%lu",
             (unsigned long)txok, (unsigned long)txfail, (unsigned long)txlast,
             (unsigned long)txmax, (unsigned long)crc, (unsigned long)len, (unsigned long)other);
    const uint8_t ids[] = {1, 2, 5};
    for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
        uint8_t id = ids[i];
        if (id == self) continue;
        const ring_diag_peer_t *d = &peer[id];
        if (!d->accepted) {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=0 age=NA max_gap=NA RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (int)d->rssi, (double)d->snr);
        } else {
            ESP_LOGI(TAG, "RX%u: raw=%lu valid=%lu age=%lu ms max_gap=%lu ms RSSI=%d SNR=%.1f",
                     (unsigned)id, (unsigned long)d->rx, (unsigned long)d->accepted,
                     (unsigned long)(now - d->last_ms), (unsigned long)d->max_gap_ms,
                     (int)d->rssi, (double)d->snr);
        }
    }
}

static const int s_servo_pins[SLOT_COUNT] = {
    PIN_SERVO_1, PIN_SERVO_2, PIN_SERVO_3,
    PIN_SERVO_4, PIN_SERVO_5, PIN_SERVO_6
};

typedef struct {
    uint16_t default_us;
    uint16_t pick_us;
    uint16_t drop_us;
} servo_cal_t;

static const servo_cal_t s_servo_cal[SLOT_COUNT] = {
    {1850, 1200, 2400},
    {1050,  450, 1725},
    {1250,  500, 1800},
    {1200,  540, 1825},
    {1275,  675, 1950},
    {1300,  580, 1925}
};

/* Vektor eksak segi enam (0, 60, 120, 180, 240, 300 derajat) untuk CoG: D^2 = X^2 + 3*Y^2 */
static const int32_t s_hex_x[SLOT_COUNT] = { 2,  1, -1, -2, -1,  1 };
static const int32_t s_hex_y[SLOT_COUNT] = { 0,  1,  1,  0, -1, -1 };

static bool s_ledc_ready[SLOT_COUNT];
static lora_t *s_radio;
static QueueHandle_t s_drop_queue;
static SemaphoreHandle_t s_servo_mutex;
static TaskHandle_t s_drop_task;
static bool s_servo_fault;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_slots[SLOT_COUNT];
static bool s_releasing[SLOT_COUNT];
static int64_t s_servo_return_us[SLOT_COUNT];
static uint8_t s_active_id;
static uint8_t s_last_seq;
static bool s_seq_seen;
static uint8_t s_payload_family = PAYLOAD_FAMILY_PANTRY;
static uint8_t s_pending_cmd;
static int64_t s_pending_cmd_us;

static uint16_t s_last_event_token;
static bool s_event_seen;
static bool s_ack_valid;
static uint8_t s_ack_toggle;

static bool s_reset_pending;
static bool s_rx_dock_servo_pending;
static bool s_rx_pick_pending;
static uint8_t s_rx_pick_red;
static uint8_t s_rx_pick_green;
static uint8_t s_rx_pick_event;
static uint8_t s_rx_pick_toggle;
static bool s_reply_pending;

static bool s_has_pantry;
static bool s_docked;
static bool s_ever_docked;
static bool s_pantry_event_pending;
static uint8_t s_stock_red = 6;
static uint8_t s_stock_green = 6;
static int64_t s_last_main_us;
static int64_t s_last_pantry_us;

static uint32_t s_rx_main;
static uint32_t s_tx_drone;
static uint32_t s_tx_errors;
static uint32_t s_tx_error_logged_ms;
static bool s_tx_error_active;
static bool s_tx_error_notified;
static uint32_t s_drops_ok;
static uint32_t s_drops_rejected;

static const char *payload_name(uint8_t payload)
{
    if (payload == PAYLOAD_RED) return "MERAH";
    if (payload == PAYLOAD_GREEN) return "HIJAU";
    if (payload == PAYLOAD_BALL) return "BALL";
    if (payload == PAYLOAD_CUBE) return "CUBE";
    return "KOSONG";
}

static void slots_to_text(char text[SLOT_COUNT + 1])
{
    portENTER_CRITICAL(&s_mux);
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        text[i] = s_slots[i] == PAYLOAD_RED ? 'R' :
                  s_slots[i] == PAYLOAD_GREEN ? 'G' :
                  s_slots[i] == PAYLOAD_BALL ? 'B' :
                  s_slots[i] == PAYLOAD_CUBE ? 'C' : '-';
    }
    portEXIT_CRITICAL(&s_mux);
    text[SLOT_COUNT] = '\0';
}

static bool pack_slots(uint16_t *packed_out, uint8_t *ack_out)
{
    uint16_t packed = 0;
    bool valid = true;
    portENTER_CRITICAL(&s_mux);
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        uint8_t payload = s_slots[i];
        uint8_t value = 0;
        if (payload == PAYLOAD_EMPTY) {
            value = 0;
        } else if (s_payload_family == PAYLOAD_FAMILY_PANTRY) {
            if (payload == PAYLOAD_RED) value = 1;
            else if (payload == PAYLOAD_GREEN) value = 2;
            else valid = false;
        } else if (s_payload_family == PAYLOAD_FAMILY_ICE_OVEN) {
            if (payload == PAYLOAD_BALL) value = 1;
            else if (payload == PAYLOAD_CUBE) value = 2;
            else valid = false;
        } else {
            valid = false;
        }
        packed |= (uint16_t)(value << (10 - 2 * i));
    }
    *ack_out = (uint8_t)((s_ack_valid ? 0x80u : 0u) | (s_ack_toggle << 6));
    portEXIT_CRITICAL(&s_mux);
    if (valid) *packed_out = packed;
    return valid;
}

bool drone_select_payload_family(uint8_t family)
{
    if (family != PAYLOAD_FAMILY_PANTRY && family != PAYLOAD_FAMILY_ICE_OVEN) return false;
    bool empty = true;
    portENTER_CRITICAL(&s_mux);
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (s_slots[i] != PAYLOAD_EMPTY || s_releasing[i]) {
            empty = false;
            break;
        }
    }
    if (empty) s_payload_family = family;
    portEXIT_CRITICAL(&s_mux);
    if (empty) {
        ESP_LOGI(TAG, "Mode payload dipilih: %s",
                 family == PAYLOAD_FAMILY_PANTRY ? "MERAH-HIJAU" : "BALL-CUBE");
    } else {
        ESP_LOGW(TAG, "Pergantian jenis payload ditolak: magazine belum kosong");
    }
    return empty;
}

static uint32_t pulse_to_duty(uint16_t pulse_us)
{
    return (uint32_t)(((uint64_t)pulse_us * (1UL << SERVO_PWM_BITS) + 10000UL) / 20000UL);
}

static esp_err_t servo_write(unsigned slot, uint16_t pulse_us)
{
    if (slot >= SLOT_COUNT || pulse_us < SERVO_MIN_US || pulse_us > SERVO_MAX_US) return ESP_ERR_INVALID_ARG;
    if (!DRONE_ACTUATOR_MODE || !s_servo_mutex || !s_ledc_ready[slot]) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_servo_mutex, pdMS_TO_TICKS(20)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)slot, pulse_to_duty(pulse_us));
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)slot);
    xSemaphoreGive(s_servo_mutex);
    return err;
}

static void servo_stop_all(void)
{
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (s_ledc_ready[i]) {
            esp_err_t err = ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
            if (err != ESP_OK) ESP_LOGE(TAG, "Gagal stop GPIO%d: %s", s_servo_pins[i], esp_err_to_name(err));
        }
    }
}

static esp_err_t servo_init(void)
{
    if (!DRONE_ACTUATOR_MODE) return ESP_OK;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        const servo_cal_t *cal = &s_servo_cal[i];
        if (cal->default_us < SERVO_MIN_US || cal->default_us > SERVO_MAX_US ||
            cal->pick_us < SERVO_MIN_US || cal->pick_us > SERVO_MAX_US ||
            cal->drop_us < SERVO_MIN_US || cal->drop_us > SERVO_MAX_US) return ESP_ERR_INVALID_ARG;
        for (unsigned j = 0; j < i; ++j) {
            if (s_servo_pins[i] == s_servo_pins[j]) return ESP_ERR_INVALID_ARG;
        }
        esp_err_t err = pinMode((uint8_t)s_servo_pins[i], INPUT_PULLDOWN);
        if (err != ESP_OK) return err;
    }
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        ledc_channel_config_t channel = {
            .gpio_num = s_servo_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0
        };
        err = ledc_channel_config(&channel);
        if (err != ESP_OK) return err;
        s_ledc_ready[i] = true;
        err = servo_write(i, s_servo_cal[i].pick_us);
        if (err != ESP_OK) return err;
        ESP_LOGI(TAG, "SERVO %u GPIO%d: DEFAULT=%u PICK=%u DROP=%u us (awal=PICK)", i + 1, s_servo_pins[i],
                 (unsigned)s_servo_cal[i].default_us, (unsigned)s_servo_cal[i].pick_us,
                 (unsigned)s_servo_cal[i].drop_us);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STARTUP_GAP_MS));
    }
    return ESP_OK;
}

static void move_empty_slots_to_default_on_dock(void)
{
    if (RING_DIAG_ONLY || !DRONE_ACTUATOR_MODE) return;

    unsigned moved = 0;
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        bool move_this;
        portENTER_CRITICAL(&s_mux);
        move_this = !s_servo_fault && s_docked &&
                    (s_slots[i] == PAYLOAD_EMPTY) && !s_releasing[i];
        portEXIT_CRITICAL(&s_mux);

        if (!move_this) continue;

        esp_err_t err = servo_write(i, s_servo_cal[i].default_us);
        if (err != ESP_OK) {
            portENTER_CRITICAL(&s_mux);
            s_servo_fault = true;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGE(TAG, "Servo slot %u gagal ke DEFAULT saat dock: %s", i + 1, esp_err_to_name(err));
            return;
        }
        moved++;
    }
    if (moved > 0) {
        ESP_LOGI(TAG, "DOCK SERVO: %u slot kosong bergerak ke posisi DEFAULT", moved);
    }
}

static void handle_pick_event(uint8_t red, uint8_t green, uint8_t event, uint8_t toggle)
{
    if (event == 0) {
        portENTER_CRITICAL(&s_mux);
        s_event_seen = false;
        s_ack_valid = false;
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (event > 12) return;

    uint16_t token = (uint16_t)(((uint16_t)red << 8) | ((uint16_t)green << 4) | event);
    unsigned slot = (unsigned)((event - 1u) % SLOT_COUNT);
    uint8_t payload = (event <= SLOT_COUNT) ? PAYLOAD_GREEN : PAYLOAD_RED;
    bool new_event, eligible;

    portENTER_CRITICAL(&s_mux);
    new_event = !s_event_seen || s_ack_toggle != toggle;
    if (!new_event) {
        if (s_last_event_token != token) s_ack_valid = false;
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    s_ack_valid = false;
    eligible = (s_active_id == DRONE_UNIT_ID) && s_docked && !s_servo_fault &&
               (s_slots[slot] == PAYLOAD_EMPTY) && !s_releasing[slot] &&
               (s_payload_family == PAYLOAD_FAMILY_PANTRY);
    portEXIT_CRITICAL(&s_mux);

    if (!eligible) return;
    if (DRONE_ACTUATOR_MODE) {
        esp_err_t err = servo_write(slot, (unsigned)s_servo_cal[slot].pick_us);
        if (err != ESP_OK) {
            portENTER_CRITICAL(&s_mux);
            s_servo_fault = true;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGE(TAG, "PWM PICK slot %u gagal; aktuator dikunci: %s", slot + 1, esp_err_to_name(err));
            return;
        }
    }

    portENTER_CRITICAL(&s_mux);
    s_slots[slot] = payload;
    s_last_event_token = token;
    s_event_seen = true;
    s_ack_valid = true;
    s_ack_toggle = toggle;
    portEXIT_CRITICAL(&s_mux);

    char text[SLOT_COUNT + 1];
    slots_to_text(text);
    ESP_LOGI(TAG, "PICK %s: slot %u=%s, magazine=%s, PWM=%u us (uji tanpa payload)",
             DRONE_ACTUATOR_MODE ? "UJI SERVO" : "VIRTUAL",
             slot + 1, payload_name(payload), text, (unsigned)s_servo_cal[slot].pick_us);
}

static bool drop_allowed(int64_t now)
{
    bool allowed;
    portENTER_CRITICAL(&s_mux);
    allowed = !s_servo_fault && s_active_id == DRONE_UNIT_ID && s_has_pantry &&
              !s_pantry_event_pending && !s_docked && s_ever_docked &&
              s_last_main_us > 0 && s_last_pantry_us > 0 &&
              (now - s_last_main_us) <= (int64_t)MAIN_FRESH_MS * 1000 &&
              (now - s_last_pantry_us) <= (int64_t)PANTRY_FRESH_MS * 1000;
    portEXIT_CRITICAL(&s_mux);
    return allowed;
}

/* Pilih subset `want` slot dari `elig_mask` yang menghasilkan sisa beban paling seimbang */
static uint8_t pick_balanced_drop_mask(uint8_t occ_mask, uint8_t elig_mask, unsigned want)
{
    uint8_t best_mask = 0;
    int32_t best_cost = INT32_MAX;

    for (uint8_t sub = 1; sub < (1u << SLOT_COUNT); ++sub) {
        if ((sub & elig_mask) != sub) continue;
        unsigned cnt = 0;
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (sub & (1u << i)) cnt++;
        }
        if (cnt != want) continue;

        uint8_t rem = (uint8_t)(occ_mask & (uint8_t)~sub);
        int32_t sx = 0, sy = 0;
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (rem & (1u << i)) {
                sx += s_hex_x[i];
                sy += s_hex_y[i];
            }
        }
        int32_t cost = sx * sx + 3 * sy * sy;
        if (cost < best_cost) {
            best_cost = cost;
            best_mask = sub;
        }
    }
    return best_mask;
}

static void start_drop(uint8_t drop_code)
{
    uint8_t cmd = (uint8_t)(drop_code >> 4);
    bool code_red = ((drop_code >> 2) & 1u) != 0;
    bool is_batch = (cmd >= CMD_BATCH_2 && cmd <= CMD_BATCH_6);
    bool drop_all = (cmd == CMD_DROP_ALL1 || cmd == CMD_DROP_ALL2);
    unsigned req_count = drop_all ? SLOT_COUNT :
                         is_batch ? (unsigned)(cmd - CMD_BATCH_2 + 2) : 1u;

    bool is_red = is_batch ? code_red : (cmd == CMD_MAIN2 || cmd == CMD_DROP_ALL2);
    int64_t now = esp_timer_get_time();
    uint8_t payload;

    portENTER_CRITICAL(&s_mux);
    payload = !is_red ?
              (s_payload_family == PAYLOAD_FAMILY_PANTRY ? PAYLOAD_GREEN : PAYLOAD_BALL) :
              (s_payload_family == PAYLOAD_FAMILY_PANTRY ? PAYLOAD_RED : PAYLOAD_CUBE);
    portEXIT_CRITICAL(&s_mux);

    if (!drop_allowed(now)) {
        portENTER_CRITICAL(&s_mux);
        s_drops_rejected++;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "DROP %s %s ditolak: dock, status LoRa, atau riwayat landing belum aman",
                 drop_all ? "ALL" : is_batch ? "BATCH" : "ONE", payload_name(payload));
        return;
    }

    bool matched[SLOT_COUNT] = {false};
    unsigned match_count = 0;
    int first_slot = -1;
    bool busy = false;

    portENTER_CRITICAL(&s_mux);
    if (s_servo_fault || s_active_id != DRONE_UNIT_ID || s_docked || s_pantry_event_pending) {
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (s_releasing[i]) {
            busy = true;
            break;
        }
    }
    if (!busy) {
        uint8_t occ_mask = 0;
        uint8_t elig_mask = 0;
        unsigned elig_cnt = 0;
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (s_slots[i] != PAYLOAD_EMPTY) occ_mask |= (uint8_t)(1u << i);
            if (s_slots[i] == payload && !s_releasing[i]) {
                elig_mask |= (uint8_t)(1u << i);
                elig_cnt++;
            }
        }
        if (elig_cnt > 0) {
            unsigned want = (req_count < elig_cnt) ? req_count : elig_cnt;
            uint8_t chosen = drop_all ? elig_mask : pick_balanced_drop_mask(occ_mask, elig_mask, want);
            for (unsigned i = 0; i < SLOT_COUNT; ++i) {
                if (chosen & (1u << i)) {
                    matched[i] = true;
                    s_releasing[i] = true;
                    if (first_slot < 0) first_slot = (int)i;
                    match_count++;
                }
            }
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (busy) {
        ESP_LOGW(TAG, "Perintah ditolak: servo masih menjalankan siklus uji");
        return;
    }
    if (match_count == 0) {
        portENTER_CRITICAL(&s_mux);
        s_drops_rejected++;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "DROP %s %s ditolak: tidak ada slot yang sesuai",
                 drop_all ? "ALL" : is_batch ? "BATCH" : "ONE", payload_name(payload));
        return;
    }

    if (!DRONE_ACTUATOR_MODE) {
        portENTER_CRITICAL(&s_mux);
        if (s_servo_fault || s_active_id != DRONE_UNIT_ID || s_docked || s_pantry_event_pending) {
            for (unsigned i = 0; i < SLOT_COUNT; ++i) {
                if (matched[i]) s_releasing[i] = false;
            }
            portEXIT_CRITICAL(&s_mux);
            return;
        }
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (matched[i]) {
                s_slots[i] = PAYLOAD_EMPTY;
                s_releasing[i] = false;
                s_drops_ok++;
            }
        }
        portEXIT_CRITICAL(&s_mux);

        char slots[SLOT_COUNT + 1];
        slots_to_text(slots);
        ESP_LOGI(TAG, "DROP %s VIRTUAL: %s (%u slot), magazine=%s",
                 drop_all ? "ALL" : is_batch ? "BATCH" : "ONE",
                 payload_name(payload), match_count, slots);
        return;
    }

    if (!drop_allowed(esp_timer_get_time())) {
        portENTER_CRITICAL(&s_mux);
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (matched[i]) s_releasing[i] = false;
        }
        portEXIT_CRITICAL(&s_mux);
        return;
    }

    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        if (!matched[i]) continue;
        esp_err_t err = servo_write(i, (unsigned)s_servo_cal[i].drop_us);
        if (err != ESP_OK) {
            portENTER_CRITICAL(&s_mux);
            for (unsigned j = i; j < SLOT_COUNT; ++j) {
                if (matched[j]) s_releasing[j] = false;
            }
            s_servo_fault = true;
            s_drops_rejected++;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGE(TAG, "PWM uji slot %u gagal: %s", i + 1, esp_err_to_name(err));
            return;
        }
        s_servo_return_us[i] = esp_timer_get_time() + (int64_t)SERVO_DROP_HOLD_MS * 1000;
    }

    if (drop_all || is_batch) {
        ESP_LOGI(TAG, "DROP %s UJI SERVO: %s (%u slot serentak ke DROP, tanpa payload)",
                 drop_all ? "ALL" : "BATCH", payload_name(payload), match_count);
    } else {
        ESP_LOGI(TAG, "DROP UJI SERVO: %s slot %d, PWM=%u us (tanpa payload)",
                 payload_name(payload), first_slot + 1, (unsigned)s_servo_cal[first_slot].drop_us);
    }
}

static void service_servo_returns(void)
{
    if (!DRONE_ACTUATOR_MODE) return;
    int64_t now = esp_timer_get_time();
    for (unsigned i = 0; i < SLOT_COUNT; ++i) {
        bool releasing;
        portENTER_CRITICAL(&s_mux);
        releasing = s_releasing[i];
        portEXIT_CRITICAL(&s_mux);

        if (!releasing || now < s_servo_return_us[i]) continue;

        esp_err_t err = servo_write(i, (unsigned)s_servo_cal[i].default_us);
        if (err != ESP_OK) {
            s_servo_return_us[i] = now + 200000;
            portENTER_CRITICAL(&s_mux);
            s_servo_fault = true;
            portEXIT_CRITICAL(&s_mux);
            ESP_LOGE(TAG, "Servo slot %u gagal kembali ke posisi tahan: %s", i + 1, esp_err_to_name(err));
            continue;
        }
        portENTER_CRITICAL(&s_mux);
        s_releasing[i] = false;
        s_slots[i] = PAYLOAD_EMPTY;
        s_drops_ok++;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGI(TAG, "DROP SELESAI: slot %u DEFAULT %u us; slot simulasi kosong",
                 i + 1, (unsigned)s_servo_cal[i].default_us);
    }
}

static void reply_node5(void)
{
    int64_t now = esp_timer_get_time();
    uint8_t active_id;
    int64_t last_main_us;
    portENTER_CRITICAL(&s_mux);
    active_id = s_active_id;
    last_main_us = s_last_main_us;
    portEXIT_CRITICAL(&s_mux);

    if (active_id != DRONE_UNIT_ID || !last_main_us ||
        (now - last_main_us) > (int64_t)MAIN_FRESH_MS * 1000) return;

    uint16_t packed = 0;
    uint8_t ack = 0;
    if (!pack_slots(&packed, &ack)) {
        portENTER_CRITICAL(&s_mux);
        s_tx_errors++;
        uint32_t err_cnt = s_tx_errors;
        portEXIT_CRITICAL(&s_mux);

        uint32_t now_ms = (uint32_t)(now / 1000);
        if (err_cnt == 1 || (uint32_t)(now_ms - s_tx_error_logged_ms) >= TX_ERROR_LOG_MS) {
            ESP_LOGE(TAG, "Telemetri slot tidak cocok dengan protokol 12-bit, total gagal=%lu",
                     (unsigned long)err_cnt);
            s_tx_error_logged_ms = now_ms;
            s_tx_error_notified = true;
        }
        s_tx_error_active = true;
        return;
    }

    const uint8_t pkt[PKT_LEN] = {
        s_node_id,
        (uint8_t)(ack | (DRONE_UNIT_ID << 4) | ((packed >> 8) & 0x0Fu)),
        (uint8_t)(packed & 0xFFu)
    };
    esp_err_t err = ring_send(s_radio, pkt, PKT_LEN);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_tx_drone++;
        uint32_t err_cnt = s_tx_errors;
        portEXIT_CRITICAL(&s_mux);
        if (s_tx_error_active && s_tx_error_notified) {
            ESP_LOGI(TAG, "TX Drone pulih, total gagal=%lu", (unsigned long)err_cnt);
            s_tx_error_notified = false;
        }
        s_tx_error_active = false;
    } else {
        portENTER_CRITICAL(&s_mux);
        s_tx_errors++;
        uint32_t err_cnt = s_tx_errors;
        portEXIT_CRITICAL(&s_mux);

        uint32_t now_ms = (uint32_t)(now / 1000);
        if (err_cnt == 1 || (uint32_t)(now_ms - s_tx_error_logged_ms) >= TX_ERROR_LOG_MS) {
            ESP_LOGE(TAG, "TX Drone gagal (%s), total=%lu", esp_err_to_name(err),
                     (unsigned long)err_cnt);
            s_tx_error_logged_ms = now_ms;
            s_tx_error_notified = true;
        }
        s_tx_error_active = true;
    }
}

static void on_rx(lora_t *radio, const lora_packet_t *p, void *ctx)
{
    (void)radio;
    (void)ctx;
    if (!diag_rx(p)) return;
    const uint8_t node = p->data[0];
    const uint8_t b1 = p->data[1];
    const uint8_t b2 = p->data[2];
    const int64_t now = esp_timer_get_time();

    if (node == NODE_MAIN) {
        uint8_t low = b1 & 0x0Fu;
        uint8_t cmd = b1 >> 4;
        if (cmd > CMD_BATCH_6) return;
        bool is_batch = (cmd >= CMD_BATCH_2 && cmd <= CMD_BATCH_6);
        if (is_batch && (low & 0x08u) != 0) return;
        uint8_t target = is_batch ? (uint8_t)(low & 0x03u) : low;
        if (target < 1 || target > 3) return;
        bool is_red = is_batch && (((low >> 2) & 1u) != 0);

        bool changed;
        portENTER_CRITICAL(&s_mux);
        changed = (target != s_active_id);
        s_active_id = target;
        s_last_main_us = now;
        s_rx_main++;
        if (changed) {
            s_has_pantry = false;
            s_pending_cmd = CMD_NONE;
        }
        portEXIT_CRITICAL(&s_mux);

        if (changed) {
            xQueueReset(s_drop_queue);
            ESP_LOGI(TAG, "Drone pilihan=%u, unit lokal=%u, status=%s", target, DRONE_UNIT_ID,
                     target == DRONE_UNIT_ID ? "AKTIF" : "NONAKTIF");
        }
        diag_accept(NODE_MAIN);

        if (cmd == CMD_NONE) {
            if (!s_seq_seen || (uint8_t)(b2 - s_last_seq) < 128) {
                s_seq_seen = true;
                s_last_seq = b2;
            }
            return;
        }
        if (!s_seq_seen) return;
        uint8_t delta = (uint8_t)(b2 - s_last_seq);
        if (delta == 0 || delta >= 128) return;
        s_last_seq = b2;

        if (!RING_DIAG_ONLY && target == DRONE_UNIT_ID) {
            if (cmd == CMD_RESET_PRS) {
                portENTER_CRITICAL(&s_mux);
                s_pending_cmd = CMD_NONE;
                s_reset_pending = true;
                portEXIT_CRITICAL(&s_mux);
                if (s_drop_task) xTaskNotifyGive(s_drop_task);
            } else if (cmd == CMD_MAIN1 || cmd == CMD_MAIN2 ||
                       cmd == CMD_DROP_ALL1 || cmd == CMD_DROP_ALL2 || is_batch) {
                uint8_t code = (uint8_t)((cmd << 4) | (is_red ? 0x04u : 0x00u));
                portENTER_CRITICAL(&s_mux);
                s_pending_cmd = code;
                s_pending_cmd_us = now;
                portEXIT_CRITICAL(&s_mux);
            }
        }
        return;
    }

    if (node != NODE_PANTRY) return;

    uint8_t active_id;
    int64_t last_main_us;
    portENTER_CRITICAL(&s_mux);
    active_id = s_active_id;
    last_main_us = s_last_main_us;
    portEXIT_CRITICAL(&s_mux);

    if (active_id != DRONE_UNIT_ID || !last_main_us ||
        (now - last_main_us) > (int64_t)MAIN_FRESH_MS * 1000) return;

    uint8_t red = (uint8_t)(b1 >> 4);
    uint8_t green = (uint8_t)(b1 & 0x0Fu);
    uint8_t target = (uint8_t)((b2 >> 5) & 3u);
    uint8_t landed = (uint8_t)((b2 >> 4) & 1u);
    if (target != DRONE_UNIT_ID) return;
    uint8_t toggle = b2 >> 7;
    uint8_t event = (uint8_t)(b2 & 0x0Fu);
    if (red > 6 || green > 6 || landed > 1 || event > 12) return;

    diag_accept(NODE_PANTRY);

    bool docked = (landed == 1);
    bool changed;
    bool newly_docked;
    uint8_t pending_drop_code = 0;

    portENTER_CRITICAL(&s_mux);
    changed = !s_has_pantry || (docked != s_docked);
    newly_docked = docked && (!s_has_pantry || !s_docked);
    s_has_pantry = true;
    s_docked = docked;
    s_pantry_event_pending = (event != 0);
    if (docked) s_ever_docked = true;
    s_stock_red = red;
    s_stock_green = green;
    s_last_pantry_us = now;

    if (!RING_DIAG_ONLY && newly_docked) {
        s_rx_dock_servo_pending = true;
    }

    if (!RING_DIAG_ONLY && (docked || event == 0)) {
        s_rx_pick_red = red;
        s_rx_pick_green = green;
        s_rx_pick_event = event;
        s_rx_pick_toggle = toggle;
        s_rx_pick_pending = true;
    }

    if (s_pending_cmd != 0) {
        uint8_t code = s_pending_cmd;
        s_pending_cmd = 0;
        if ((now - s_pending_cmd_us) <= (int64_t)MAIN_FRESH_MS * 1000 && !docked && event == 0) {
            pending_drop_code = code;
        }
    }
    s_reply_pending = true;
    portEXIT_CRITICAL(&s_mux);

    if (changed) {
        ESP_LOGI(TAG, "DOCK: %s (laporan Pantry)", docked ? "MENDARAT" : "LEPAS");
    }
    if (pending_drop_code != 0) {
        if (xQueueSend(s_drop_queue, &pending_drop_code, 0) != pdTRUE) {
            ESP_LOGW(TAG, "Antrean DROP penuh, CMD diabaikan");
        }
    }
    if (s_drop_task) xTaskNotifyGive(s_drop_task);
}

static void drop_task(void *arg)
{
    (void)arg;
    for (;;) {
        bool do_reset = false;
        bool do_dock_default = false;
        bool do_pick = false;
        uint8_t p_red = 0, p_green = 0, p_event = 0, p_toggle = 0;
        bool do_reply = false;

        portENTER_CRITICAL(&s_mux);
        if (s_reset_pending) {
            s_reset_pending = false;
            do_reset = true;
        }
        if (s_rx_dock_servo_pending) {
            s_rx_dock_servo_pending = false;
            do_dock_default = true;
        }
        if (s_rx_pick_pending) {
            s_rx_pick_pending = false;
            do_pick = true;
            p_red = s_rx_pick_red;
            p_green = s_rx_pick_green;
            p_event = s_rx_pick_event;
            p_toggle = s_rx_pick_toggle;
        }
        if (s_reply_pending) {
            s_reply_pending = false;
            do_reply = true;
        }
        portEXIT_CRITICAL(&s_mux);

        if (do_reset) {
            ESP_LOGW(TAG, "CMD_RESET_PRS diterima: reset servo & reboot Drone...");
            xQueueReset(s_drop_queue);
            if (DRONE_ACTUATOR_MODE) {
                for (unsigned i = 0; i < SLOT_COUNT; ++i) {
                    (void)servo_write(i, s_servo_cal[i].pick_us);
                }
                vTaskDelay(pdMS_TO_TICKS(150));
                servo_stop_all();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            esp_restart();
        }

        /* Saat baru dock, slot kosong ke DEFAULT dulu sebelum memproses event PICK */
        if (do_dock_default) {
            move_empty_slots_to_default_on_dock();
        }
        if (do_pick) {
            handle_pick_event(p_red, p_green, p_event, p_toggle);
        }
        if (do_reply) {
            reply_node5();
        }

        uint8_t drop_code;
        while (xQueueReceive(s_drop_queue, &drop_code, 0) == pdTRUE) {
            start_drop(drop_code);
        }
        service_servo_returns();

        bool more_work = (uxQueueMessagesWaiting(s_drop_queue) > 0);
        if (!more_work) {
            portENTER_CRITICAL(&s_mux);
            more_work = s_reset_pending || s_rx_dock_servo_pending || s_rx_pick_pending || s_reply_pending;
            portEXIT_CRITICAL(&s_mux);
        }
        if (!more_work) {
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SERVO_TASK_POLL_MS));
        }
    }
}

static void status_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATUS_INTERVAL_MS));
        diag_report(NODE_DRONE);

        char slots[SLOT_COUNT + 1];
        slots_to_text(slots);
        uint8_t counts[PAYLOAD_CUBE + 1] = {0};
        bool docked;
        uint8_t stock_red, stock_green;
        uint32_t rx_main, tx_drone, tx_errors, drops_ok, drops_rejected;

        portENTER_CRITICAL(&s_mux);
        for (unsigned i = 0; i < SLOT_COUNT; ++i) {
            if (s_slots[i] <= PAYLOAD_CUBE) counts[s_slots[i]]++;
        }
        docked = s_docked;
        stock_red = s_stock_red;
        stock_green = s_stock_green;
        rx_main = s_rx_main;
        tx_drone = s_tx_drone;
        tx_errors = s_tx_errors;
        drops_ok = s_drops_ok;
        drops_rejected = s_drops_rejected;
        portEXIT_CRITICAL(&s_mux);

        ESP_LOGI(TAG, "RING: dock=%s slot=%s isi R%u/G%u/B%u/C%u PRS=R%u/G%u RX1=%lu TX5=%lu gagal=%lu drop=%lu tolak=%lu",
                 docked ? "YA" : "TIDAK", slots,
                 (unsigned)counts[PAYLOAD_RED], (unsigned)counts[PAYLOAD_GREEN],
                 (unsigned)counts[PAYLOAD_BALL], (unsigned)counts[PAYLOAD_CUBE],
                 (unsigned)stock_red, (unsigned)stock_green,
                 (unsigned long)rx_main, (unsigned long)tx_drone,
                 (unsigned long)tx_errors, (unsigned long)drops_ok,
                 (unsigned long)drops_rejected);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "RING DIAG=%d guard=%u ms TX timeout=%u ms",
             RING_DIAG_ONLY, (unsigned)RING_GUARD_MS, (unsigned)RING_TX_TIMEOUT_MS);

    s_drop_queue = xQueueCreate(8, sizeof(uint8_t));
    configASSERT(s_drop_queue);
    s_servo_mutex = xSemaphoreCreateMutex();
    configASSERT(s_servo_mutex);

    lora_config_t cfg = LORA_CONFIG_DEFAULT(PIN_LORA_MOSI, PIN_LORA_MISO,
                                            PIN_LORA_SCK, PIN_LORA_NSS,
                                            PIN_LORA_RST, PIN_LORA_DIO0);
    cfg.frequency_hz = LORA_FREQ_HZ;
    cfg.sf = LORA_SF7;
    cfg.bw = LORA_BW_250K;
    cfg.cr = LORA_CR_4_5;
    cfg.preamble_len = 8;
    cfg.crc = true;
    cfg.keep_crc_error_packets = true; /* CRC rusak hanya dihitung, tidak diproses. */
    cfg.header_mode = LORA_HEADER_EXPLICIT;
    cfg.implicit_payload_len = PKT_LEN;
    cfg.ldro = LORA_LDRO_OFF;
    cfg.tx_power_mw = LORA_TX_POWER_MW;

    ESP_ERROR_CHECK(lora_begin(&cfg, &s_radio));
    ESP_LOGW(TAG, "Uji meja tanpa payload, linkage, propeller, dan ESC aktif; kalibrasi individual enam servo");

    esp_err_t servo_err = RING_DIAG_ONLY ? ESP_OK : servo_init();
    if (servo_err != ESP_OK) {
        servo_stop_all();
        ESP_LOGE(TAG, "Inisialisasi servo gagal: %s; ring tidak dimulai", esp_err_to_name(servo_err));
        return;
    }

    configASSERT(xTaskCreate(drop_task, "drone_drop", 4096, NULL, 5, &s_drop_task) == pdPASS);
    configASSERT(xTaskCreate(status_task, "drone_status", 3072, NULL, 2, NULL) == pdPASS);

    ESP_ERROR_CHECK(lora_start_receive(s_radio, on_rx, NULL));

    ESP_LOGI(TAG, "SIAP: Drone V5.11 RING-STABLE Node 5, ring 1->2->5->1, servo=%s, SF7 BW250K %.0f mW",
             RING_DIAG_ONLY ? "OFF (DIAG)" : DRONE_ACTUATOR_MODE ? "UJI FISIK" : "VIRTUAL",
             (double)LORA_TX_POWER_MW);
    ESP_LOGI(TAG, "Mode Pantry merah/hijau; Ball/Cube menunggu PRS Ice/Oven");
}
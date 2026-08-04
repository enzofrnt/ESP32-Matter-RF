#include <stdio.h>
#include <inttypes.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "driver/gpio.h"

extern "C" {
#include <cc1101.h>
#include <rf_protocol.h>
}

#include <esp_matter.h>
#include <esp_matter_core.h>
#include <esp_matter_endpoint.h>
#include <esp_matter_attribute.h>

#include <app/clusters/on-off-server/on-off-server.h>
#include <app/server/Server.h>

// --- Thread safety for Matter stack access ---
#include <platform/CHIPDeviceLayer.h>
// ---------------------------------------------

static const char *TAG = "TX_MATTER";

// --- RF communication tuning ---------------------------------------------
#define NUM_RELAYS          8
#define MAX_COMM_FAILURES   3     // consecutive failed transactions -> offline
#define RF_TX_RETRIES       3     // (re)transmissions per transaction
#define RF_ACK_TIMEOUT_MS   120   // ACK wait window per transmission
#define RF_INTER_RELAY_MS   30    // breathing room between relays during sync
#define RF_TASK_CORE        1     // APP core (isolated from Wi-Fi/BLE on core 0)
#ifdef CONFIG_SYNC_STATUS_INTERVAL_SEC
#define SYNC_INTERVAL_SEC   CONFIG_SYNC_STATUS_INTERVAL_SEC
#else
#define SYNC_INTERVAL_SEC   30
#endif

typedef struct {
    uint8_t relay_idx_1based;
    bool state;
} rf_command_t;

static QueueHandle_t rf_command_queue = NULL;

// Shared relay state. Everything RF-related runs in the single rf_task; only
// the Matter attribute callback (CHIP thread) also touches these. They are
// single-byte values marked volatile; the periodic sync self-heals any rare
// interleaving. (A mutex is intentionally avoided here to prevent lock-order
// inversion with the CHIP stack lock taken in update_matter_state().)
static volatile bool    g_state[NUM_RELAYS]         = {false};
static uint16_t         g_endpoint_ids[NUM_RELAYS]  = {0};
static volatile uint8_t g_comm_failures[NUM_RELAYS] = {0};
static volatile bool    g_relay_offline[NUM_RELAYS] = {false};

// Sequence number used to correlate an ACK with the request that produced it.
// Only ever accessed from rf_task, so no synchronization is required.
static uint8_t g_seq = 0;

// --- RF helpers ----------------------------------------------------------

static int rssi(char raw) {
    uint8_t rssi_dec = (uint8_t)raw;
    uint8_t rssi_offset = 74;
    if (rssi_dec >= 128) return ((int)(rssi_dec - 256) / 2) - rssi_offset;
    return (rssi_dec / 2) - rssi_offset;
}

// Perform a single RF transaction (with retransmission) and wait for a
// sequence-matched ACK.
//   op         : 'S' (set state) or 'Q' (query state)
//   relay_1b   : relay index 1..8
//   set_state  : desired state (only used for 'S')
//   ack_state  : out - state reported by the relay in its ACK (may be NULL)
// Returns true if a valid, sequence-matched ACK was received.
static bool rf_do_transaction(char op, uint8_t relay_1b, bool set_state, bool *ack_state)
{
    CCPACKET tx;
    CCPACKET rx;
    uint8_t seq = ++g_seq;

    tx.data[0] = (uint8_t)op;
    tx.data[1] = (uint8_t)('0' + relay_1b);
    if (op == RF_PROTO_OP_SET) {
        tx.data[2] = (uint8_t)(set_state ? '1' : '0');
        tx.data[3] = seq;
        tx.length  = 4;
    } else { // 'Q'
        tx.data[2] = seq;
        tx.length  = 3;
    }

    for (int attempt = 0; attempt < RF_TX_RETRIES; attempt++) {
        bool tx_ok = sendData(tx); // false if channel busy (CCA) or FIFO error

        if (tx_ok) {
            // Make sure we are listening, then wait for the ACK window.
            setRxState();
            int64_t deadline = esp_timer_get_time() + (int64_t)RF_ACK_TIMEOUT_MS * 1000;
            for (;;) {
                int64_t rem = deadline - esp_timer_get_time();
                if (rem <= 0) break;
                uint32_t rem_ms = (uint32_t)((rem + 999) / 1000);

                // Wake on the GDO0 ISR, then ALWAYS poll the FIFO: a missed or
                // coalesced interrupt must never strand a packet in the FIFO.
                (void)cc1101_wait_packet(rem_ms);

                if (receiveData(&rx) > 0 && rx.crc_ok &&
                    rx.length >= RF_PROTO_ACK_LEN && rx.data[0] == RF_PROTO_OP_ACK &&
                    (uint8_t)(rx.data[1] - '0') == relay_1b &&
                    rx.data[4] == seq) {
                    if (ack_state) *ack_state = (rx.data[3] == '1');
                    return true;
                }
                // Not our ACK (empty FIFO / stale / foreign): keep waiting.
            }
        }

        // Back off a little before retransmitting (increasing delay).
        vTaskDelay(pdMS_TO_TICKS(15 * (attempt + 1)));
    }

    return false;
}

// --- Matter state update (notifies Home Assistant) ----------------------
static void update_matter_state(uint8_t relay_idx_0based, bool state)
{
    if (relay_idx_0based >= NUM_RELAYS) return;

    uint16_t endpoint_id = g_endpoint_ids[relay_idx_0based];
    if (endpoint_id == 0) {
        ESP_LOGW(TAG, "SYNC: Endpoint ID not set for relay %d", relay_idx_0based + 1);
        return;
    }

    // Skip if already up to date (avoids redundant reports / feedback loops).
    if (g_state[relay_idx_0based] == state) {
        return;
    }

    // Update the local copy BEFORE calling attribute::update so the PRE_UPDATE
    // callback sees g_state == desired and does not re-trigger an RF command.
    g_state[relay_idx_0based] = state;

    esp_matter_attr_val_t val;
    memset(&val, 0, sizeof(esp_matter_attr_val_t));
    val.type  = 0x10; // ZCL Boolean
    val.val.b = state;

    // All Matter interactions must happen with the CHIP stack lock held.
    chip::DeviceLayer::PlatformMgr().LockChipStack();
    esp_err_t err = esp_matter::attribute::update(
        endpoint_id,
        chip::app::Clusters::OnOff::Id,
        chip::app::Clusters::OnOff::Attributes::OnOff::Id,
        &val
    );
    chip::DeviceLayer::PlatformMgr().UnlockChipStack();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "SYNC: Updated Matter state for relay %d (endpoint %d) -> %d",
                 relay_idx_0based + 1, endpoint_id, (int)state);
    } else {
        ESP_LOGE(TAG, "SYNC: Failed to update Matter state: %s", esp_err_to_name(err));
    }
}

// --- High-level operations (own the g_* bookkeeping) ---------------------

// Apply a "set state" command coming from Matter.
static void rf_set_relay(uint8_t relay_1b, bool state)
{
    int idx = (int)relay_1b - 1;
    bool ack_state = state;

    ESP_LOGI(TAG, "RF: set relay %u -> %d", relay_1b, (int)state);

    if (rf_do_transaction(RF_PROTO_OP_SET, relay_1b, state, &ack_state)) {
        g_comm_failures[idx] = 0;
        g_relay_offline[idx] = false;
        if (ack_state != state) {
            // The relay confirmed a different state than requested: publish the
            // real state to Matter/HA instead of leaving a stale requested value.
            ESP_LOGW(TAG, "RF: relay %u state mismatch (asked %d, got %d) - reflecting reality",
                     relay_1b, (int)state, (int)ack_state);
            update_matter_state((uint8_t)idx, ack_state);
        } else {
            g_state[idx] = ack_state;
        }
    } else {
        ESP_LOGW(TAG, "RF: NO ACK for relay %u set (timeout)", relay_1b);
        if (g_comm_failures[idx] < 0xFF) g_comm_failures[idx]++;
        if (g_comm_failures[idx] >= MAX_COMM_FAILURES && !g_relay_offline[idx]) {
            g_relay_offline[idx] = true;
            ESP_LOGE(TAG, "RF: relay %u marked OFFLINE after %d failures",
                     relay_1b, g_comm_failures[idx]);
        }
    }
}

// Drain and execute any pending Matter commands (keeps them responsive even
// while a periodic sync sweep is in progress).
static void rf_drain_commands(void)
{
    rf_command_t cmd;
    while (xQueueReceive(rf_command_queue, &cmd, 0) == pdTRUE) {
        rf_set_relay(cmd.relay_idx_1based, cmd.state);
    }
}

// Periodic reconciliation: read each relay's real state and correct drift.
static void rf_sync_all(void)
{
    for (int i = 0; i < NUM_RELAYS; i++) {
        // Pending user commands take priority over the sync sweep.
        rf_drain_commands();

        uint8_t relay_1b = (uint8_t)(i + 1);
        bool actual;

        if (rf_do_transaction(RF_PROTO_OP_QUERY, relay_1b, false, &actual)) {
            g_comm_failures[i] = 0;
            if (g_relay_offline[i]) {
                ESP_LOGI(TAG, "SYNC: relay %u back ONLINE", relay_1b);
                g_relay_offline[i] = false;
            }

            if (g_state[i] != actual) {
                ESP_LOGW(TAG, "SYNC: mismatch relay %u (Matter=%d, relay=%d), correcting",
                         relay_1b, (int)g_state[i], (int)actual);
                bool ack;
                if (rf_do_transaction(RF_PROTO_OP_SET, relay_1b, g_state[i], &ack)) {
                    g_state[i] = ack;
                } else {
                    // Could not correct the relay: reflect reality in the UI.
                    update_matter_state((uint8_t)i, actual);
                }
            }
        } else {
            if (g_comm_failures[i] < 0xFF) g_comm_failures[i]++;
            if (g_comm_failures[i] >= MAX_COMM_FAILURES && !g_relay_offline[i]) {
                g_relay_offline[i] = true;
                ESP_LOGE(TAG, "SYNC: relay %u marked OFFLINE after %d failures",
                         relay_1b, g_comm_failures[i]);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(RF_INTER_RELAY_MS));
    }
}

// --- Single RF owner task ------------------------------------------------
// One task owns the radio: it serves Matter commands (queue) with priority and
// runs the periodic sync when idle. Pinned to core 1 to keep RF timing away
// from the Wi-Fi/BLE/Matter stack (pinned to core 0 in sdkconfig).
static void rf_task(void *pvParameters)
{
    ESP_LOGI(TAG, "RF task started (sync interval: %d s)", (int)SYNC_INTERVAL_SEC);

    // Let Wi-Fi / Matter settle before hitting the radio hard.
    vTaskDelay(pdMS_TO_TICKS(5000));

    TickType_t next_sync = xTaskGetTickCount();
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (next_sync > now) ? (next_sync - now) : 0;

        rf_command_t cmd;
        if (xQueueReceive(rf_command_queue, &cmd, wait) == pdTRUE) {
            rf_set_relay(cmd.relay_idx_1based, cmd.state);
            rf_drain_commands();
        } else {
            rf_sync_all();
            next_sync = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)SYNC_INTERVAL_SEC * 1000);
        }
    }
}

// --- Matter callbacks ----------------------------------------------------
static esp_err_t app_attribute_update_cb(esp_matter::attribute::callback_type_t type,
                                        uint16_t endpoint_id, uint32_t cluster_id,
                                        uint32_t attribute_id, esp_matter_attr_val_t *val,
                                        void *priv_data)
{
    if (type != esp_matter::attribute::PRE_UPDATE) {
        return ESP_OK;
    }

    if (cluster_id == chip::app::Clusters::OnOff::Id &&
        attribute_id == chip::app::Clusters::OnOff::Attributes::OnOff::Id) {

        int idx = (int)(intptr_t)priv_data;
        if (idx >= 0 && idx < NUM_RELAYS) {
            bool desired = val->val.b;

            // Reject commands to an offline relay (restore previous value).
            if (g_relay_offline[idx]) {
                ESP_LOGE(TAG, "COMM: relay %d OFFLINE - command rejected", idx + 1);
                val->val.b = g_state[idx];
                return ESP_ERR_INVALID_STATE;
            }

            // Only enqueue on a real change (prevents feedback loops: when we
            // call update_matter_state() ourselves, g_state is already updated).
            if (g_state[idx] != desired) {
                rf_command_t cmd;
                cmd.relay_idx_1based = (uint8_t)(idx + 1);
                cmd.state = desired;

                if (xQueueSend(rf_command_queue, &cmd, 0) == pdTRUE) {
                    // Only commit the desired state once the command is actually
                    // queued, so Matter/HA never shows a state we never sent.
                    g_state[idx] = desired;
                    ESP_LOGI(TAG, "Queued RF command for relay %d", cmd.relay_idx_1based);
                } else {
                    ESP_LOGE(TAG, "RF queue full: command rejected for relay %d", idx + 1);
                    val->val.b = g_state[idx];
                    return ESP_ERR_NO_MEM;
                }
            }
        }
    }
    return ESP_OK;
}

static void app_event_cb(const chip::DeviceLayer::ChipDeviceEvent *event, intptr_t arg)
{
    switch (event->Type) {
    case chip::DeviceLayer::DeviceEventType::kInterfaceIpAddressChanged:
        ESP_LOGI(TAG, "Interface IP Address Changed");
        break;
    case chip::DeviceLayer::DeviceEventType::kCommissioningComplete:
        ESP_LOGI(TAG, "Commissioning Complete");
        break;
    default:
        break;
    }
}

static void factory_reset_button_task(void *pvParameters)
{
    gpio_reset_pin(GPIO_NUM_0);
    gpio_set_direction(GPIO_NUM_0, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_0, GPIO_PULLUP_ONLY);

    ESP_LOGI(TAG, "Monitoring BOOT button for Factory Reset (Hold 5s)");

    while (1) {
        if (gpio_get_level(GPIO_NUM_0) == 0) {
            int hold_sec = 0;
            while (gpio_get_level(GPIO_NUM_0) == 0 && hold_sec < 50) {
                vTaskDelay(pdMS_TO_TICKS(100));
                hold_sec++;
            }
            if (hold_sec >= 50) {
                ESP_LOGE(TAG, "FACTORY RESET TRIGGERED!");
                esp_matter::factory_reset();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static esp_err_t init_cc1101_from_kconfig(void)
{
    uint8_t freq = CFREQ_433;
    uint8_t mode = CSPEED_38400;

#if defined(CONFIG_CC1101_FREQ_315)
    freq = CFREQ_315;
#elif defined(CONFIG_CC1101_FREQ_868)
    freq = CFREQ_868;
#endif

#if defined(CONFIG_CC1101_SPEED_4800)
    mode = CSPEED_4800;
#elif defined(CONFIG_CC1101_SPEED_9600)
    mode = CSPEED_9600;
#elif defined(CONFIG_CC1101_SPEED_19200)
    mode = CSPEED_19200;
#endif

    esp_err_t ret = init(freq, mode);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CC1101 init failed");
        return ESP_FAIL;
    }

    setSyncWord(RF_PROTO_SYNC_H, RF_PROTO_SYNC_L);
    int channel = 0;
#ifdef CONFIG_CC1101_CHANNEL
    channel = CONFIG_CC1101_CHANNEL;
#endif
    setChannel(channel);
    disableAddressCheck();
    setTxPowerAmp(POWER_0db);

    return ESP_OK;
}

extern "C" void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition was truncated and needs to be erased");
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    rf_command_queue = xQueueCreate(10, sizeof(rf_command_t));

    bool cc1101_initialized = (init_cc1101_from_kconfig() == ESP_OK);

    esp_matter::node::config_t node_config;
    esp_matter::node_t *node = esp_matter::node::create(&node_config, app_attribute_update_cb, nullptr);
    if (node == nullptr) {
        ESP_LOGE(TAG, "Failed to create Matter node!");
        return;
    }

    for (int i = 0; i < NUM_RELAYS; i++) {
        esp_matter::endpoint::on_off_light::config_t ep_cfg;
        ep_cfg.on_off.on_off = false;
        esp_matter::endpoint_t *endpoint = esp_matter::endpoint::on_off_light::create(node, &ep_cfg, esp_matter::ENDPOINT_FLAG_NONE, (void *)(intptr_t)i);
        if (endpoint != nullptr) {
            g_endpoint_ids[i] = esp_matter::endpoint::get_id(endpoint);
            ESP_LOGI(TAG, "Created endpoint %d for relay %d", g_endpoint_ids[i], i + 1);
        }
    }

    ret = esp_matter::start(app_event_cb);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Matter start failed: %s (0x%x)", esp_err_to_name(ret), ret);
        ESP_LOGW(TAG, "Continuing in RF-only mode (Matter disabled)");
    } else {
        ESP_LOGI(TAG, "Matter started successfully");
    }

    xTaskCreate(factory_reset_button_task, "factory_reset", 3072, NULL, 2, NULL);

    // Without a working radio no RF task consumes the command queue: mark all
    // relays offline so the attribute callback rejects commands right away
    // instead of silently queueing the first few and dropping the rest.
    if (!cc1101_initialized) {
        ESP_LOGE(TAG, "CC1101 unavailable: marking all relays OFFLINE");
        for (int i = 0; i < NUM_RELAYS; i++) {
            g_relay_offline[i] = true;
        }
    }

    // Single RF owner task, pinned to the APP core to isolate RF timing from
    // the Wi-Fi/BLE/Matter stack (pinned to core 0). Falls back to no affinity
    // on a single-core build.
    if (cc1101_initialized) {
#if CONFIG_FREERTOS_UNICORE
        const BaseType_t rf_core = tskNO_AFFINITY;
#else
        const BaseType_t rf_core = RF_TASK_CORE;
#endif
        BaseType_t created = xTaskCreatePinnedToCore(rf_task, "rf_task", 6144, NULL, 5, NULL, rf_core);
        if (created != pdPASS) {
            ESP_LOGE(TAG, "Failed to create RF task (out of memory?)");
        }
    }

    ESP_LOGI(TAG, "System Started");
}

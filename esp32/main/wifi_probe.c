#include "wifi_probe.h"
#include "wifi_state.h"
#include "wifi_credentials.generated.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

static WifiState state;
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_netif_t *sta_netif;
static esp_err_t init_error;

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    uint32_t now = (uint32_t)(esp_timer_get_time()/1000);
    portENTER_CRITICAL(&state_lock);
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        WifiState_Started(&state, now);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *event = data;
        WifiState_Disconnected(&state, now, event->reason);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        WifiState_GotIP(&state);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
        WifiState_LostIP(&state);
    }
    portEXIT_CRITICAL(&state_lock);
    if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
        /* Reassociate so the normal disconnect event schedules a DHCP retry. */
        (void)esp_wifi_disconnect();
    }
}

static esp_err_t start_wifi(void)
{
    esp_err_t error;
#define TRY(call) do { error = (call); if (error != ESP_OK) return error; } while (0)
    /* Do not erase an existing NVS partition automatically on init failure. */
    TRY(nvs_flash_init());
    TRY(esp_netif_init());
    TRY(esp_event_loop_create_default());
    sta_netif = esp_netif_create_default_wifi_sta();
    if (!sta_netif) return ESP_ERR_NO_MEM;
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    TRY(esp_wifi_init(&init));
    TRY(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    TRY(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));
    TRY(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, wifi_event, NULL));
    TRY(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t config = {0};
    _Static_assert(sizeof(WIFI_SSID_BYTES) <= sizeof(config.sta.ssid), "SSID too long");
    _Static_assert(sizeof(WIFI_PASSWORD_BYTES) <= sizeof(config.sta.password), "PSK too long");
    memcpy(config.sta.ssid, WIFI_SSID_BYTES, sizeof(WIFI_SSID_BYTES));
    memcpy(config.sta.password, WIFI_PASSWORD_BYTES, sizeof(WIFI_PASSWORD_BYTES));
    config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    TRY(esp_wifi_set_mode(WIFI_MODE_STA));
    TRY(esp_wifi_set_config(WIFI_IF_STA, &config));
    TRY(esp_wifi_start());
    TRY(esp_wifi_set_ps(WIFI_PS_NONE));
#undef TRY
    return ESP_OK;
}

esp_err_t WifiProbe_Start(void)
{
    WifiState_Init(&state);
    init_error = start_wifi();
    return init_error;
}

void WifiProbe_Poll(uint32_t now)
{
    if (init_error != ESP_OK) return;
    portENTER_CRITICAL(&state_lock);
    bool connect = WifiState_Poll(&state, now);
    portEXIT_CRITICAL(&state_lock);
    if (connect) {
        esp_err_t error = esp_wifi_connect();
        if (error != ESP_OK) {
            portENTER_CRITICAL(&state_lock);
            WifiState_ConnectError(&state, now, error);
            portEXIT_CRITICAL(&state_lock);
        }
    }
}

bool WifiProbe_IsOnline(void)
{
    portENTER_CRITICAL(&state_lock);
    bool online = state.online;
    portEXIT_CRITICAL(&state_lock);
    esp_netif_ip_info_t ip = {0};
    return init_error == ESP_OK && online && sta_netif &&
           esp_netif_get_ip_info(sta_netif, &ip) == ESP_OK && ip.ip.addr != 0;
}

void WifiProbe_Report(uint32_t now)
{
    portENTER_CRITICAL(&state_lock);
    WifiState copy = state;
    portEXIT_CRITICAL(&state_lock);
    esp_netif_ip_info_t ip = {0};
    bool online = copy.online && sta_netif &&
        esp_netif_get_ip_info(sta_netif, &ip) == ESP_OK && ip.ip.addr != 0;
    wifi_ap_record_t ap = {0};
    bool have_rssi = online && esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    printf("WIFI_LINK: {\"uptime_ms\":%" PRIu32 ",\"state\":\"%s\","
           "\"ip\":\"" IPSTR "\",\"gateway\":\"" IPSTR "\","
           "\"rssi_valid\":%s,\"rssi_dbm\":%d,\"attempts\":%" PRIu32 ","
           "\"disconnects\":%" PRIu32 ",\"ip_events\":%" PRIu32 ","
           "\"last_reason\":%u,\"last_api_error\":%" PRId32 ","
           "\"init_error\":%d,\"network_motion_commands\":true}\n",
           now, init_error != ESP_OK ? "INIT_ERROR" : online ? "ONLINE" :
           copy.started ? "CONNECTING" : "WAITING",
           IP2STR(&ip.ip), IP2STR(&ip.gw), have_rssi ? "true" : "false",
           have_rssi ? (int)ap.rssi : 0, copy.attempts, copy.disconnects,
           copy.ip_events, (unsigned)copy.last_reason, copy.last_api_error, (int)init_error);
}

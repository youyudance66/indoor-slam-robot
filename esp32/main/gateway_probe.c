/* Temporary stationary hotspot diagnostic. No command socket or motion hooks. */
#include <stdint.h>
#include <unistd.h>
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "ping/ping_sock.h"
#include "ros_target.generated.h"
#include "wifi_probe.h"

#define PROBE_COUNT 720
#define HISTORY 4
#define GATEWAY_DIAG_PORT 8891

struct sample { uint32_t seq, finish_ms, elapsed_ms, timeout; };
static struct {
    char magic[4];
    uint32_t gateway, run_id;
    struct sample history[HISTORY];
} report = {.magic={'G','W','P','1'}};
_Static_assert(sizeof(report)==76, "gateway report wire size");
static int output = -1;
static struct sockaddr_in host;

static void gateway_sample(esp_ping_handle_t ping, uint32_t timed_out)
{
    const uint32_t finish = (uint32_t)(esp_timer_get_time()/1000);
    uint16_t seq;
    uint32_t elapsed;
    if (esp_ping_get_profile(ping, ESP_PING_PROF_SEQNO, &seq, sizeof(seq)) != ESP_OK ||
        esp_ping_get_profile(ping, ESP_PING_PROF_TIMEGAP, &elapsed, sizeof(elapsed)) != ESP_OK ||
        seq == 0 || elapsed > 1000) return;
    report.history[(seq-1u)%HISTORY] = (struct sample){seq, finish, elapsed, timed_out};
    /* Repeat recent records so an uplink stall does not erase the local measurement. */
    (void)sendto(output, &report, sizeof(report), MSG_DONTWAIT,
                 (struct sockaddr *)&host, sizeof(host));
}

static void success(esp_ping_handle_t ping, void *arg) {(void)arg; gateway_sample(ping,0);}
static void timeout(esp_ping_handle_t ping, void *arg) {(void)arg; gateway_sample(ping,1);}
static void finished(esp_ping_handle_t ping, void *arg)
{
    (void)arg;
    close(output);
    output = -1;
    (void)esp_ping_stop(ping);
    (void)esp_ping_delete_session(ping);
}

static void gateway_start_task(void *arg)
{
    (void)arg;
    esp_netif_ip_info_t ip = {0};
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!netif) goto done;
    int ifidx = esp_netif_get_netif_impl_index(netif);
    if (ifidx <= 0) goto done;
    for (int i=0; i<360; ++i) {
        if (WifiProbe_IsOnline() && esp_netif_get_ip_info(netif,&ip)==ESP_OK && ip.gw.addr) break;
        ip.gw.addr=0;
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    host = (struct sockaddr_in){.sin_family=AF_INET,.sin_port=htons(GATEWAY_DIAG_PORT)};
    if (!ip.gw.addr || !ip.netmask.addr || inet_pton(AF_INET, ROS_AGENT_ADDRESS, &host.sin_addr)!=1 ||
        ip.gw.addr==ip.ip.addr || ip.gw.addr==host.sin_addr.s_addr ||
        (ip.gw.addr & ip.netmask.addr)!=(ip.ip.addr & ip.netmask.addr) ||
        (host.sin_addr.s_addr & ip.netmask.addr)!=(ip.ip.addr & ip.netmask.addr)) goto done;
    output = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (output < 0) goto done;
    report.gateway=ip.gw.addr;
    report.run_id=esp_random();
    esp_ping_config_t cfg=ESP_PING_DEFAULT_CONFIG();
    cfg.count=PROBE_COUNT;
    cfg.interval_ms=250;
    cfg.timeout_ms=220;
    cfg.data_size=16;
    cfg.task_prio=1;
    cfg.interface=(uint32_t)ifidx;
    IP_SET_TYPE_VAL(cfg.target_addr, IPADDR_TYPE_V4);
    ip4_addr_set_u32(ip_2_ip4(&cfg.target_addr), ip.gw.addr);
    esp_ping_callbacks_t cbs={.on_ping_success=success,.on_ping_timeout=timeout,.on_ping_end=finished};
    esp_ping_handle_t ping=NULL;
    if (esp_ping_new_session(&cfg,&cbs,&ping)!=ESP_OK) goto done;
    if (esp_ping_start(ping)!=ESP_OK) {
        (void)esp_ping_delete_session(ping);
        goto done;
    }
    vTaskDelete(NULL);
    return;
done:
    if (output>=0) {close(output); output=-1;}
    ESP_LOGW("gateway_diag", "Stationary gateway diagnostics did not start");
    vTaskDelete(NULL);
}

void GatewayProbe_Start(void)
{
    if (xTaskCreate(gateway_start_task,"gateway_start",3072,NULL,1,NULL)!=pdPASS)
        ESP_LOGW("gateway_diag", "Could not start diagnostic task");
}

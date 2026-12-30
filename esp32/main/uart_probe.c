#include <inttypes.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "probe_link.h"
#include "wifi_probe.h"
#include "ros_probe.h"
#include "telemetry_bridge.h"
#include "control_runtime.h"
#include "lidar_bridge.h"
#include "wireless_endpoint.h"
static Telemetry telemetry;
static uint64_t receive_us;
// 底板状态、运动和 IMU 数据交给遥测模块；串口应答也由这里交给控制状态机。
static void telemetry_frame(void *ctx,uint8_t command,const uint8_t *data,uint8_t length){
    Telemetry_Frame(ctx,command,data,length,receive_us);
    if(command==MSG_STATUS && length==60) TelemetryBridge_RecordWheels(ctx);
    ControlRuntime_Frame(command,data,length,receive_us/1000);
}

// 底板链路：GPIO4 TX 接 STM32 PA10，GPIO5 RX 接 PA9，共地；雷达使用另一条 UART2。
#define PROBE_UART UART_NUM_1
#define PROBE_TX_GPIO 4
#define PROBE_RX_GPIO 5

static void report(const ProbeLink *p, uint32_t now, uint32_t uart_errors,
                   uint32_t transport_errors, uint32_t tx_requests)
{
    const uint8_t *s = p->status;
    bool linked = ProbeLink_Connected(p, now);
    printf("UART_LINK: {\"uptime_ms\":%" PRIu32 ",\"state\":\"%s\","
           "\"rx_status\":%" PRIu32 ",\"rx_info\":%" PRIu32 ","
           "\"rx_imu\":%" PRIu32 ",\"rx_motion\":%" PRIu32 ","
           "\"tx_requests\":%" PRIu32 ",\"completed_requests\":%" PRIu32 ","
           "\"ack_timeouts\":%" PRIu32 ",\"ack_rejections\":%" PRIu32 ","
           "\"parser_bad_checksum\":%" PRIu32 ",\"parser_bad_length\":%" PRIu32 ","
           "\"parser_gap_timeouts\":%" PRIu32 ",\"malformed_frames\":%" PRIu32 ","
           "\"esp_uart_errors\":%" PRIu32 ",\"esp_transport_errors\":%" PRIu32 ","
           "\"status_age_ms\":%" PRId32 ",\"protocol\":%u,\"firmware\":%" PRIu32 ","
           "\"stm32_time_ms\":%" PRIu32 ",\"flags\":%u,\"faults\":%u,"
           "\"speed_left_mm_s\":%d,\"speed_right_mm_s\":%d,"
           "\"target_left_mm_s\":%d,\"target_right_mm_s\":%d,"
           "\"duty_left_permille\":%d,\"duty_right_permille\":%d,"
           "\"counts_left\":%" PRId32 ",\"counts_right\":%" PRId32 ","
           "\"battery_mv\":%u,\"stm32_rx_overflow\":%u,\"stm32_uart_errors\":%u,"
           "\"stm32_bad_checksum\":%u,\"stm32_tx_drops\":%u,\"stm32_timing_overruns\":%u}\n",
           now, linked ? (ProbeLink_Stationary(p) ? "LINK_OK" : "STATE_UNSAFE") : "WAITING",
           p->status_frames, p->info_frames, p->imu_frames, p->motion_frames,
           tx_requests, p->completed_requests, p->ack_timeouts, p->ack_rejections,
           p->parser.bad_checksum, p->parser.bad_length, p->parser.timed_out,
           p->malformed_frames, uart_errors, transport_errors,
           p->have_status ? (int32_t)(now-p->status_ms) : -1,
           (unsigned)p->info[0], (uint32_t)Robot_GetI32(p->info+28),
           (uint32_t)Robot_GetI32(s), (unsigned)Robot_GetU16(s+4), (unsigned)Robot_GetU16(s+6),
           Robot_GetI16(s+8), Robot_GetI16(s+10), Robot_GetI16(s+12), Robot_GetI16(s+14),
           Robot_GetI16(s+38), Robot_GetI16(s+40), Robot_GetI32(s+42), Robot_GetI32(s+46),
           (unsigned)Robot_GetU16(s+36), (unsigned)Robot_GetU16(s+50),
           (unsigned)Robot_GetU16(s+52), (unsigned)Robot_GetU16(s+54),
           (unsigned)Robot_GetU16(s+56), (unsigned)Robot_GetU16(s+58));
}

void GatewayProbe_Start(void);

// ESP32 的应用入口负责初始化本地串口和网关，再在运行中接收底板帧。
void app_main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    vTaskDelay(pdMS_TO_TICKS(2000));
    uint32_t flash_size = 0;
    ESP_ERROR_CHECK(esp_flash_get_size(NULL, &flash_size));
    printf("UART_PROBE: {\"firmware\":\"robot_ros_lidar_control_0.2.0\",\"tx_gpio\":%d,"
           "\"rx_gpio\":%d,\"baud\":115200,\"readonly\":false,"
           "\"flash_bytes\":%" PRIu32 ",\"psram_bytes\":%zu}\n",
           PROBE_TX_GPIO, PROBE_RX_GPIO, flash_size, esp_psram_get_size());
    if (flash_size != 16777216u || !esp_psram_is_initialized() ||
        esp_psram_get_size() != 8388608u) {
        for (;;) {
            puts("UART_PROBE_ERROR: unexpected Flash/PSRAM; UART not started");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    const uart_config_t config = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT
    };
    QueueHandle_t events;
    ESP_ERROR_CHECK(uart_driver_install(PROBE_UART, 4096, 0, 32, &events, 0));
    ESP_ERROR_CHECK(uart_param_config(PROBE_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(PROBE_UART, PROBE_TX_GPIO, PROBE_RX_GPIO,
                                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    esp_err_t wifi_error = WifiProbe_Start();
    printf("WIFI_INIT: {\"error\":%d,\"network_motion_commands\":true}\n", (int)wifi_error);
    ProbeLink link;
    ProbeLink_Init(&link);
    Telemetry_Init(&telemetry);
    link.observer=telemetry_frame;link.observer_context=&telemetry;
    uint32_t now = (uint32_t)(esp_timer_get_time()/1000);
    ControlRuntime_Init((uint64_t)esp_timer_get_time()/1000);
    bool ros_started = RosProbe_Start();
    printf("ROS_INIT: {\"started\":%s,\"network_motion_commands\":true}\n", ros_started ? "true" : "false");
    const bool lidar_started = LidarBridge_Start();
    GatewayProbe_Start();
    printf("WIRELESS_CONTROL: {\"ready\":%s}\n",WirelessEndpoint_Start()?"true":"false");
    printf("LIDAR_TASK: {\"started\":%s}\n", lidar_started ? "true" : "false");
    uint32_t last_query = now-1000u, last_report = now-1000u;
    uint32_t uart_errors = 0, transport_errors = 0, tx_requests = 0;
    uint8_t command = CMD_INFO;
    uint8_t rx[256], tx[ROBOT_MAX_FRAME];
    for (;;) {
        // 读到的是一批串口字节而非一帧；逐字节交给协议解析，控制帧和底板回包通过各自状态机处理。
        int received = uart_read_bytes(PROBE_UART, rx, sizeof(rx), pdMS_TO_TICKS(10));
        receive_us = (uint64_t)esp_timer_get_time();
        now = (uint32_t)(receive_us/1000);
        WifiProbe_Poll(now);
        ProbeLink_Tick(&link, now);
        uint32_t prior_generation=telemetry.generation;
        if (received > 0) ProbeLink_Feed(&link, rx, (size_t)received, now);
        else if (received < 0) {++transport_errors;ControlRuntime_TransportFault(receive_us/1000);}
        uart_event_t event;
        while (xQueueReceive(events, &event, 0)) {
            if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
                event.type == UART_PARITY_ERR || event.type == UART_FRAME_ERR) {
                ++uart_errors;
                ControlRuntime_TransportFault(receive_us/1000);
                printf("UART_EVENT: {\"type\":%d,\"count\":%" PRIu32 "}\n", event.type, uart_errors);
                if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                    ESP_ERROR_CHECK(uart_flush_input(PROBE_UART));
                    link.parser.used = 0;
                }
            }
        }
        if(telemetry.generation!=prior_generation){link.have_info=false;link.info_roundtrip=false;link.query_roundtrip=false;}
        TelemetryBridge_Update(&telemetry,&link,now,uart_errors,transport_errors);
        size_t control_length=ControlRuntime_Poll(&telemetry,&link,tx,sizeof(tx));
        if(control_length && uart_write_bytes(PROBE_UART,tx,control_length)!=(int)control_length){
            ++transport_errors;ControlRuntime_TransportFault(receive_us/1000);
        }
        if (!control_length && !link.waiting && (uint32_t)(now-last_query) >= 1000u) {
            size_t length = ProbeLink_Query(&link, command, now, tx, sizeof(tx));
            if (length == 5) {
                if (uart_write_bytes(PROBE_UART, tx, length) != (int)length) ++transport_errors;
                ++tx_requests;
            }
            last_query = now;
            command = command == CMD_INFO ? CMD_QUERY : CMD_INFO;
        }
        if ((uint32_t)(now-last_report) >= 1000u) {
            report(&link, now, uart_errors, transport_errors, tx_requests);
            WifiProbe_Report(now);
            const uint8_t *m=telemetry.motion.data,*i=telemetry.imu.data;
            printf("TELEMETRY: {\"uptime_ms\":%" PRIu32 ",\"generation\":%" PRIu32 ",\"clock_resets\":%" PRIu32 ","
                   "\"motion_ms\":%" PRIu32 ",\"x_mm\":%" PRId32 ",\"y_mm\":%" PRId32 ",\"yaw_mrad\":%" PRId32 ","
                   "\"v_mm_s\":%d,\"w_mrad_s\":%d,\"imu_ms\":%" PRIu32 ",\"imu_flags\":%u,"
                   "\"accel_mg\":[%d,%d,%d],\"gyro_mrad_s\":[%d,%d,%d],\"imu_age_ms\":%u}\n",
                   now,telemetry.generation,telemetry.resets,(uint32_t)Robot_GetI32(m),Robot_GetI32(m+4),Robot_GetI32(m+8),Robot_GetI32(m+12),
                   Robot_GetI16(m+16),Robot_GetI16(m+18),(uint32_t)Robot_GetI32(i),(unsigned)Robot_GetU16(i+4),
                   Robot_GetI16(i+8),Robot_GetI16(i+10),Robot_GetI16(i+12),Robot_GetI16(i+14),Robot_GetI16(i+16),Robot_GetI16(i+18),(unsigned)Robot_GetU16(i+38));
            RosProbe_Report(now);
            ControlRuntime_Report(receive_us/1000);
            last_report = now;
        }
    }
}

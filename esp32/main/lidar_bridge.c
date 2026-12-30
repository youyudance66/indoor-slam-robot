#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include "lidar_bridge.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "ros_target.generated.h"
#include "wifi_probe.h"

// 雷达 UART2 接收原始扫描字节，通过独立 UDP 8889 送电脑；不经过 micro-ROS Agent。
#define LIDAR_UART UART_NUM_2
#define RX_CAPACITY 256
#define LIDAR_UDP_PORT 8889

/* ESP32-S3 is little-endian. Capture header precedes unmodified UART bytes. */
struct CaptureHeader {
    char magic[4];
    uint32_t boot, sequence, uptime_ms;
    uint32_t frame_errors, parity_errors, rx_overruns, udp_drops;
};
_Static_assert(sizeof(struct CaptureHeader) == 32, "wire header size");
static struct {
    struct CaptureHeader header;
    uint8_t raw[RX_CAPACITY];
} packet = { .header.magic = {'L', 'D', 'R', '2'} };

/* One datagram per batch, with the previous original record as loss recovery.
 * Each record keeps its independent ESP32 timestamp, sequence and UART counters.
 * ESP32-S3 is little endian. Current and previous lengths exclude this header. */
struct RedundantHeader {
    char magic[4];
    uint16_t current_size, previous_size;
};
static struct {
    struct RedundantHeader header;
    uint8_t records[2 * sizeof(packet)];
} redundant = { .header.magic = {'L', 'D', 'R', '3'} };
_Static_assert(sizeof(struct RedundantHeader) == 8, "LDR3 header size");
_Static_assert(sizeof(redundant) == 584, "LDR3 datagram stays small");
// LDR3 可带上一块的副本，便于电脑补一个缺块；不能代替对长时间断流的检测。
static uint8_t previous_record[sizeof(packet)];

static RearLidarGuard guard;
#ifdef ROBOT_GUARDED_MOTION
static LidarGuardViews views;
#else
static RearLidarView view;
#endif
static portMUX_TYPE guard_lock=portMUX_INITIALIZER_UNLOCKED;
#ifdef ROBOT_GUARDED_MOTION
LidarGuardViews LidarBridge_GuardViews(uint64_t now){
    portENTER_CRITICAL(&guard_lock);LidarGuardViews result=views;portEXIT_CRITICAL(&guard_lock);
    if(now>=result.rear.valid_until_ms)result.rear.ready=false;
    if(now>=result.front.valid_until_ms)result.front.ready=false;
    if(now>=result.turn.valid_until_ms)result.turn.ready=false;
    return result;
}
RearLidarView LidarBridge_GuardRead(uint64_t now){ return LidarBridge_GuardViews(now).rear; }
#else
RearLidarView LidarBridge_GuardRead(uint64_t now){
    portENTER_CRITICAL(&guard_lock);RearLidarView result=view;portEXIT_CRITICAL(&guard_lock);
    if(now>=result.valid_until_ms)result.ready=false;
    return result;
}
#endif

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void lidar_task(void *arg)
{
    (void)arg;
    const int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in target = {
        .sin_family = AF_INET, .sin_port = htons(LIDAR_UDP_PORT),
    };
    if (fd < 0 || fcntl(fd, F_SETFL, O_NONBLOCK) < 0 ||
        inet_pton(AF_INET, ROS_AGENT_ADDRESS, &target.sin_addr) != 1) {
        ESP_LOGE("lidar_bridge", "UDP setup failed");
        if (fd >= 0) close(fd);
        vTaskDelete(NULL);
        return;
    }
    const uart_config_t uart = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS,
        .stop_bits = UART_STOP_BITS_1, .parity = UART_PARITY_DISABLE,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    QueueHandle_t events = NULL;
    esp_err_t error;
    if ((error = gpio_set_direction(GPIO_NUM_17, GPIO_MODE_INPUT)) != ESP_OK ||
        (error = gpio_set_pull_mode(GPIO_NUM_17, GPIO_FLOATING)) != ESP_OK ||
        (error = uart_param_config(LIDAR_UART, &uart)) != ESP_OK ||
        (error = uart_set_pin(LIDAR_UART, UART_PIN_NO_CHANGE, GPIO_NUM_18,
                              UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE)) != ESP_OK ||
        (error = uart_driver_install(LIDAR_UART, 4096, 0, 48, &events, 0)) != ESP_OK) {
        ESP_LOGE("lidar_bridge", "RX setup failed: %s", esp_err_to_name(error));
        close(fd);
        vTaskDelete(NULL);
        return;
    }
    // 每次雷达桥任务启动生成新的标识，电脑可据此分开不同启动时段的分块和序号。
    packet.header.boot = esp_random();
    ESP_LOGI("lidar_bridge", "UART2 RX GPIO18 at 115200 8N1; UDP %d", LIDAR_UDP_PORT);

    uint32_t sent_at = 0;
    size_t previous_size = 0;
    while (true) {
        // 这一批 UART 字节不一定恰好是一帧或一圈。分块编号后，上位机再拼接和组圈。
        int received = uart_read_bytes(LIDAR_UART, packet.raw, RX_CAPACITY, pdMS_TO_TICKS(20));
        uart_event_t event;
        bool overflow = false, uart_fault = false;
        while (xQueueReceive(events, &event, 0) == pdTRUE) {
            switch (event.type) {
                case UART_FRAME_ERR: ++packet.header.frame_errors; uart_fault = true; break;
                case UART_PARITY_ERR: ++packet.header.parity_errors; uart_fault = true; break;
                case UART_FIFO_OVF:
                case UART_BUFFER_FULL: ++packet.header.rx_overruns; overflow = true; break;
                default: break;
            }
        }
        // 硬件 FIFO 或驱动缓冲溢出时，当前分块不再视为连续数据；错误计数也会随之后的分块报告。
        if (overflow) {
            (void)uart_flush_input(LIDAR_UART);
            received = 0;
        }
        if (overflow || received<0 || uart_fault)RearLidar_Fault(&guard);
        if (received < 0) {
            ++packet.header.rx_overruns;
            received = 0;
            vTaskDelay(1);
        }
        const uint64_t guard_now=(uint64_t)esp_timer_get_time()/1000;
        if(received>0 && !uart_fault)RearLidar_Feed(&guard,packet.raw,(size_t)received,guard_now);
#ifdef ROBOT_GUARDED_MOTION
        const LidarGuardViews updated={RearLidar_Read(&guard,guard_now),RearLidar_FrontRead(&guard,guard_now),RearLidar_TurnRead(&guard,guard_now)};
        portENTER_CRITICAL(&guard_lock);views=updated;portEXIT_CRITICAL(&guard_lock);
#else
        const RearLidarView updated=RearLidar_Read(&guard,guard_now);
        portENTER_CRITICAL(&guard_lock);view=updated;portEXIT_CRITICAL(&guard_lock);
#endif
        const uint32_t now = now_ms();
        // | now - sent_at >= 100) {|有数据就发送；长时间没有串口字节时也尝试发空块，好让接收端区分链路存在和雷达正在出数。
        if (received > 0 || now - sent_at >= 100) {
            ++packet.header.sequence;
            packet.header.uptime_ms = now;
            const size_t size = sizeof(packet.header) + (size_t)received;
            if (!WifiProbe_IsOnline()) {
                previous_size = 0;
            } else {
                const void *data = &packet;
                size_t send_size = size;
                if (previous_size) {
                    redundant.header.current_size = (uint16_t)size;
                    redundant.header.previous_size = (uint16_t)previous_size;
                    memcpy(redundant.records, &packet, size);
                    memcpy(redundant.records + size, previous_record, previous_size);
                    data = &redundant;
                    send_size = sizeof(redundant.header) + size + previous_size;
                }
                if (sendto(fd, data, send_size, 0, (struct sockaddr *)&target,
                           sizeof(target)) != (int)send_size) {
                    ++packet.header.udp_drops;
                    previous_size = 0;
                } else {
                    memcpy(previous_record, &packet, size);
                    previous_size = size;
                }
            }
            sent_at = now;
        }
    }
}

bool LidarBridge_Start(void)
{
    return xTaskCreate(lidar_task, "lidar_bridge", 4096, NULL, 1, NULL) == pdPASS;
}

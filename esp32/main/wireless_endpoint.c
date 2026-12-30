#include "wireless_endpoint.h"
#include "wifi_probe.h"
#include "wireless_key.generated.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "psa/crypto.h"
#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <unistd.h>
#include <string.h>

#define RADIO_POLL_MS 10
#define REPLY_WAIT_MS 175

typedef struct {uint32_t ticket;bool accepted;uint8_t state;} WirelessResult;
static QueueHandle_t requests,replies;
static _Atomic uint32_t current_stop_revision;
static mbedtls_svc_key_id_t operator_key;
// UDP 8890 的 STATUS、ARM、STOP 使用独立认证；这与底板 UART 的累加校验用途不同。
static const psa_algorithm_t mac_alg=PSA_ALG_HMAC(PSA_ALG_SHA_256);

static uint64_t now_ms(void){return (uint64_t)esp_timer_get_time()/1000;}
static void randomize(uint8_t *out){esp_fill_random(out,WIRELESS_NONCE_SIZE);}
// 控制口对消息验证 HMAC；这一路负责校验控制请求，不参与雷达数据传输。
static bool verify(const WirelessPacket *packet){
    return psa_mac_verify(operator_key,mac_alg,(const uint8_t *)packet,WIRELESS_SIGNED_SIZE,
        packet->tag,sizeof(packet->tag))==PSA_SUCCESS;
}
static bool sign(WirelessPacket *packet){
    size_t length=0;
    return psa_mac_compute(operator_key,mac_alg,(const uint8_t *)packet,WIRELESS_SIGNED_SIZE,
        packet->tag,sizeof(packet->tag),&length)==PSA_SUCCESS && length==sizeof(packet->tag);
}
static int listen_udp(void){
    int fd=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if(fd<0)return -1;
    struct sockaddr_in local={.sin_family=AF_INET,.sin_port=htons(WIRELESS_PORT),.sin_addr.s_addr=htonl(INADDR_ANY)};
    if(fcntl(fd,F_SETFL,O_NONBLOCK)<0 || bind(fd,(struct sockaddr *)&local,sizeof(local))<0){close(fd);return -1;}
    return fd;
}
static bool round_trip(uint32_t ticket,uint32_t revision,uint8_t op,uint64_t received,WirelessResult *result){
    WirelessDispatch event={.ticket=ticket,.stop_revision=revision,.op=op,.received_ms=received};
    if(xQueueSend(requests,&event,0)!=pdTRUE)return false;
    const uint64_t deadline=received+REPLY_WAIT_MS;
    while(now_ms()<deadline){
        if(xQueueReceive(replies,result,pdMS_TO_TICKS(RADIO_POLL_MS))==pdTRUE && result->ticket==ticket)return true;
    }
    return false;
}
static void radio_loop(void *arg){
    (void)arg;
    WirelessWire wire={0};
    uint32_t ticket=0,wire_revision=0;
    int fd=-1;
    for(;;){
        if(!WifiProbe_IsOnline()){
            if(fd>=0){close(fd);fd=-1;}
            WirelessWire_Reset(&wire);
            vTaskDelay(pdMS_TO_TICKS(100));continue;
        }
        if(fd<0){
            fd=listen_udp();
            if(fd<0){vTaskDelay(pdMS_TO_TICKS(500));continue;}
        }
        /* One extra byte detects oversized UDP records even when recvfrom truncates. */
        uint8_t raw[sizeof(WirelessPacket)+1];
        struct sockaddr_in remote={0};socklen_t length=sizeof(remote);
        const int n=recvfrom(fd,raw,sizeof(raw),0,(struct sockaddr *)&remote,&length);
        if(n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK){close(fd);fd=-1;WirelessWire_Reset(&wire);}
        if(n==(int)sizeof(WirelessPacket) && length==sizeof(remote) && remote.sin_family==AF_INET){
            WirelessPacket in,out;memcpy(&in,raw,sizeof(in));
            const uint64_t received=now_ms(),peer=((uint64_t)remote.sin_addr.s_addr<<16)|remote.sin_port;
            const uint32_t revision=atomic_load_explicit(&current_stop_revision,memory_order_relaxed);
            if(revision!=wire_revision){WirelessWire_Reset(&wire);wire_revision=revision;}
            WirelessAction action=WirelessWire_Process(&wire,&in,sizeof(in),peer,received,verify,randomize,&out);
            if(action==WIRELESS_DISPATCH){
                WirelessResult result;
                if(round_trip(++ticket,revision,in.op,received,&result)){
                    out.kind=result.accepted?WIRELESS_OK:WIRELESS_REJECT;out.state=result.state;
                }else action=WIRELESS_IGNORE;
            }
            if(action!=WIRELESS_IGNORE && WifiProbe_IsOnline() && sign(&out))
                (void)sendto(fd,&out,sizeof(out),0,(const struct sockaddr *)&remote,sizeof(remote));
        }
        vTaskDelay(pdMS_TO_TICKS(RADIO_POLL_MS));
    }
}
bool WirelessEndpoint_Start(void){
    if(psa_crypto_init()!=PSA_SUCCESS)return false;
    psa_key_attributes_t attributes=PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attributes,PSA_KEY_TYPE_HMAC);
    psa_set_key_bits(&attributes,WIRELESS_KEY_SIZE*8);
    psa_set_key_usage_flags(&attributes,PSA_KEY_USAGE_SIGN_MESSAGE|PSA_KEY_USAGE_VERIFY_MESSAGE);
    psa_set_key_algorithm(&attributes,mac_alg);
    psa_status_t rc=psa_import_key(&attributes,wireless_operator_key,sizeof(wireless_operator_key),&operator_key);
    psa_reset_key_attributes(&attributes);
    if(rc!=PSA_SUCCESS)return false;
    requests=xQueueCreate(1,sizeof(WirelessDispatch));replies=xQueueCreate(1,sizeof(WirelessResult));
    if(requests && replies && xTaskCreate(radio_loop,"wireless_ctl",4096,NULL,2,NULL)==pdPASS)return true;
    if(requests)vQueueDelete(requests);
    if(replies)vQueueDelete(replies);
    requests=NULL;replies=NULL;(void)psa_destroy_key(operator_key);
    return false;
}
void WirelessEndpoint_SetStopRevision(uint32_t revision){
    atomic_store_explicit(&current_stop_revision,revision,memory_order_relaxed);
}
bool WirelessEndpoint_Take(WirelessDispatch *request){return requests && xQueueReceive(requests,request,0)==pdTRUE;}
void WirelessEndpoint_Reply(uint32_t ticket,bool accepted,uint8_t state){
    WirelessResult result={.ticket=ticket,.accepted=accepted,.state=state};
    if(replies)xQueueOverwrite(replies,&result);
}
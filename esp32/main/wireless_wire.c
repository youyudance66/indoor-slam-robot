#include "wireless_wire.h"
#include <string.h>
_Static_assert(sizeof(WirelessPacket)==71 && WIRELESS_SIGNED_SIZE==39,"unexpected packet layout");
static const uint8_t zeros[WIRELESS_NONCE_SIZE]={0};

void WirelessWire_Reset(WirelessWire *w){w->pending=false;}
bool WirelessWire_Fresh(uint64_t now,uint64_t received){
    return now>=received && now-received<WIRELESS_QUEUE_MS;
}
WirelessAction WirelessWire_Process(WirelessWire *w,const WirelessPacket *p,size_t size,
    uint64_t peer,uint64_t now,bool (*verify)(const WirelessPacket *),
    void (*randomize)(uint8_t *),WirelessPacket *out){
    if(size!=sizeof(*p) || memcmp(p->magic,"RWC1",4) || p->state ||
       p->op<WIRELESS_STATUS || p->op>WIRELESS_STOP ||
       (p->kind!=WIRELESS_HELLO && p->kind!=WIRELESS_REQUEST) || !verify(p))return WIRELESS_IGNORE;
    if(p->kind==WIRELESS_HELLO){
        if(memcmp(p->server,zeros,sizeof(zeros)))return WIRELESS_IGNORE;
        *out=*p;out->kind=WIRELESS_CHALLENGE;randomize(out->server);
        w->challenge=*out;w->peer=peer;w->issued_ms=now;w->pending=true;
        return WIRELESS_REPLY;
    }
    if(!w->pending || now<w->issued_ms || now-w->issued_ms>=WIRELESS_CHALLENGE_MS ||
       peer!=w->peer || p->op!=w->challenge.op ||
       memcmp(p->client,w->challenge.client,sizeof(p->client)) ||
       memcmp(p->server,w->challenge.server,sizeof(p->server)))return WIRELESS_IGNORE;
    w->pending=false;
    *out=*p;
    return WIRELESS_DISPATCH;
}
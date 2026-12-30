#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define WIRELESS_PORT 8890
#define WIRELESS_NONCE_SIZE 16
#define WIRELESS_KEY_SIZE 32
#define WIRELESS_CHALLENGE_MS 1800u
#define WIRELESS_QUEUE_MS 150u

enum { WIRELESS_HELLO=1, WIRELESS_CHALLENGE, WIRELESS_REQUEST,
       WIRELESS_OK, WIRELESS_REJECT };
enum { WIRELESS_STATUS=1, WIRELESS_ARM, WIRELESS_STOP };
typedef enum { WIRELESS_IGNORE, WIRELESS_REPLY, WIRELESS_DISPATCH } WirelessAction;

typedef struct {
    uint8_t magic[4],kind,op,state,client[WIRELESS_NONCE_SIZE],server[WIRELESS_NONCE_SIZE],tag[32];
} WirelessPacket;
#define WIRELESS_SIGNED_SIZE offsetof(WirelessPacket,tag)

typedef struct {
    WirelessPacket challenge;
    uint64_t peer,issued_ms;
    bool pending;
} WirelessWire;

void WirelessWire_Reset(WirelessWire *wire);
bool WirelessWire_Fresh(uint64_t now,uint64_t received);
WirelessAction WirelessWire_Process(WirelessWire *wire,const WirelessPacket *packet,size_t size,
    uint64_t peer,uint64_t now,bool (*verify)(const WirelessPacket *),
    void (*randomize)(uint8_t *),WirelessPacket *response);
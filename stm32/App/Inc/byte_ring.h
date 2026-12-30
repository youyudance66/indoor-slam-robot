#ifndef BYTE_RING_H
#define BYTE_RING_H
#include <stdint.h>
#define BYTE_RING_CAPACITY 256U
/* One ISR producer, one main-loop consumer. Never reset while producer runs. */
typedef struct {
  volatile uint16_t head, tail;
  uint8_t data[BYTE_RING_CAPACITY];
} ByteRing;
int ByteRing_Push(ByteRing *ring, uint8_t byte);
int ByteRing_Pop(ByteRing *ring, uint8_t *byte);
void ByteRing_Clear(ByteRing *ring); /* caller excludes producer */
#endif

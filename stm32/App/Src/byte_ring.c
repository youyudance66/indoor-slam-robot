#include "byte_ring.h"
#define BARRIER() __asm__ volatile ("" ::: "memory")
// RX 中断是唯一生产者，前台是唯一消费者；先写数据再发布 head。清空缓冲时必须排除生产者。
int ByteRing_Push(ByteRing *r, uint8_t byte)
{
  uint16_t head = r->head;
  if ((uint16_t)(head - r->tail) >= BYTE_RING_CAPACITY) return 0;
  r->data[head & (BYTE_RING_CAPACITY - 1U)] = byte;
  BARRIER();
  r->head = (uint16_t)(head + 1U);
  return 1;
}
// 主循环从 tail 取数据并发布新的 tail，ISR 才能安全复用释放出来的空间。
int ByteRing_Pop(ByteRing *r, uint8_t *byte)
{
  uint16_t tail = r->tail;
  if (tail == r->head) return 0;
  BARRIER();
  *byte = r->data[tail & (BYTE_RING_CAPACITY - 1U)];
  BARRIER();
  r->tail = (uint16_t)(tail + 1U);
  return 1;
}
// 清空通过推进读指针完成，内存中的旧字节不会再被消费。
void ByteRing_Clear(ByteRing *r) { r->tail = r->head; }

#include "robot_protocol.h"
#include <string.h>
// 多字节 UART 字段按小端逐字节组装，避免把收到的字节直接强转成可能未对齐的结构体。
uint16_t Robot_GetU16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8); }
int16_t Robot_GetI16(const uint8_t *p)
{ uint16_t v = Robot_GetU16(p); return (int16_t)(v <= 32767U ? (int32_t)v : (int32_t)v - 65536); }
int32_t Robot_GetI32(const uint8_t *p)
{
  uint32_t v = (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
  return v <= 0x7fffffffU ? (int32_t)v : -1 - (int32_t)(~v);
}
void Robot_PutU16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
void Robot_PutU32(uint8_t *p, uint32_t v)
{ p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
// 校验是从 AA 到载荷末尾逐字节累加取低 8 位，不是 CRC，也不用于身份认证。
static uint8_t checksum(const uint8_t *p, size_t n)
{ uint8_t sum=0; for (size_t i=0; i<n; ++i) sum=(uint8_t)(sum+p[i]); return sum; }
void RobotParser_Init(RobotParser *p, RobotFrameHandler handler, void *context)
{ memset(p,0,sizeof(*p)); p->handler=handler; p->context=context; }
// 两字节间隔超过阈值就放弃半帧，让后续有效帧重新找 AA 55。
void RobotParser_Expire(RobotParser *p, uint32_t now)
{
  if (p->used && (uint32_t)(now-p->last_byte_ms)>ROBOT_FRAME_GAP_MS)
  { p->used=0; ++p->timed_out; }
}
static void discard(RobotParser *p, unsigned n)
{ p->used=(uint8_t)(p->used-n); memmove(p->bytes,p->bytes+n,p->used); }
// 串口可能拆包、粘包或混入噪声；按帧头、长度和校验重同步，不假设一次接收就得到整帧。
void RobotParser_Feed(RobotParser *p, uint8_t byte, uint32_t now)
{
  RobotParser_Expire(p,now);
  p->last_byte_ms=now;
  if (p->used>=ROBOT_MAX_FRAME) discard(p,1);
  p->bytes[p->used++]=byte;
  while (p->used)
  {
    if (p->bytes[0]!=0xaa) { discard(p,1); continue; }
    if (p->used<2) break;
    if (p->bytes[1]!=0x55) { discard(p,1); continue; }
    if (p->used<4) break;
    uint8_t length=p->bytes[3];
    if (length>ROBOT_MAX_PAYLOAD) { ++p->bad_length; discard(p,1); continue; }
    unsigned total=length+5U;
    if (p->used<total) break;
    if (checksum(p->bytes,total-1U)!=p->bytes[total-1U])
    { ++p->bad_checksum; discard(p,1); continue; }
    // 找到完整且校验通过的帧才回调上层；回调结束后，这段缓冲可以被解析器复用。
    if (p->handler) p->handler(p->context,p->bytes[2],p->bytes+4,length);
    discard(p,total);
  }
}
// 发送帧的固定开销是两个帧头、命令、长度和校验，共五字节。
size_t RobotFrame_Encode(uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t *out, size_t capacity)
{
  size_t n=(size_t)len+5U;
  if (!out || len>ROBOT_MAX_PAYLOAD || capacity<n || (len && !payload)) return 0;
  out[0]=0xaa; out[1]=0x55; out[2]=cmd; out[3]=len;
  if (len) memcpy(out+4,payload,len);
  out[n-1]=checksum(out,n-1);
  return n;
}

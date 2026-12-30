#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#define ROBOT_PROTOCOL_VERSION 1U
#define ROBOT_MAX_PAYLOAD 64U
// 固定开销为帧头 2 字节、命令 1 字节、长度 1 字节、校验 1 字节。
#define ROBOT_MAX_FRAME (ROBOT_MAX_PAYLOAD + 5U)
#define ROBOT_FRAME_GAP_MS 50U
enum { CMD_VELOCITY=0x01, CMD_QUERY=0x02, CMD_PERIPHERAL=0x03,
       CMD_ESTOP=0x04, CMD_PID=0x05, CMD_INFO=0x06,
       CMD_IMU=0x07,CMD_IMU_CONFIG=0x08,CMD_GATEWAY_VELOCITY=0x09,CMD_GATEWAY_SESSION=0x0a,
       MSG_ACK=0x80, MSG_STATUS=0x81, MSG_INFO=0x82,MSG_IMU=0x83,MSG_MOTION=0x84,MSG_LOG=0x90 };
enum { REPLY_OK=0, REPLY_LENGTH=1, REPLY_VALUE=2, REPLY_LOCKED=3,
       REPLY_UNSUPPORTED=4, REPLY_BUSY=5 };
// 载荷指针借用解析器缓冲，只在回调期间有效。
typedef void (*RobotFrameHandler)(void *, uint8_t, const uint8_t *, uint8_t);
typedef struct {
  uint8_t bytes[ROBOT_MAX_FRAME];
  uint8_t used;
  uint32_t last_byte_ms, bad_checksum, bad_length, timed_out;
  RobotFrameHandler handler;
  void *context;
} RobotParser;
void RobotParser_Init(RobotParser *parser, RobotFrameHandler handler, void *context);
void RobotParser_Feed(RobotParser *parser, uint8_t byte, uint32_t now_ms);
void RobotParser_Expire(RobotParser *parser, uint32_t now_ms);
size_t RobotFrame_Encode(uint8_t command, const uint8_t *payload, uint8_t length, uint8_t *out, size_t capacity);
uint16_t Robot_GetU16(const uint8_t *p);
int16_t Robot_GetI16(const uint8_t *p);
int32_t Robot_GetI32(const uint8_t *p);
void Robot_PutU16(uint8_t *p, uint16_t v);
void Robot_PutU32(uint8_t *p, uint32_t v);
#endif

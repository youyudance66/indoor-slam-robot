#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { CONTROL_STOPPING, CONTROL_DISARMED, CONTROL_SESSION,
    CONTROL_ARM, CONTROL_WAIT_INPUT, CONTROL_ACTIVE } ControlState;
typedef enum { CONTROL_BOOT, CONTROL_LOCAL_STOP, CONTROL_LINK_LOST,
    CONTROL_FEEDBACK_STALE, CONTROL_RESET, CONTROL_BOARD_FAULT,
    CONTROL_ACK_TIMEOUT, CONTROL_ACK_REJECTED, CONTROL_BAD_INPUT,
    CONTROL_INPUT_EXPIRED, CONTROL_BOARD_DISARMED, CONTROL_TRANSPORT, CONTROL_REAR_LIDAR, CONTROL_REAR_TIME_LIMIT, CONTROL_FRONT_LIDAR, CONTROL_TURN_LIDAR,
    CONTROL_ROS_OFFLINE, CONTROL_EPOCH_INVALID, CONTROL_EPOCH_SHIFT,
    CONTROL_ROS_PROGRESS_TIMEOUT, CONTROL_WIFI_OFFLINE } ControlReason;
typedef enum { CONTROL_REJECT_NONE, CONTROL_REJECT_FRAME, CONTROL_REJECT_PRE_ARM,
    CONTROL_REJECT_RX_AFTER_POLL, CONTROL_REJECT_REPLAY, CONTROL_REJECT_FUTURE_STAMP,
    CONTROL_REJECT_STALE_STAMP, CONTROL_REJECT_NONFINITE, CONTROL_REJECT_AXES,
    CONTROL_REJECT_LIMIT } ControlRejectDetail;
/* Export only terminal events from an armed/arming session. No control inputs. */
typedef struct {
    uint64_t stop_ms, rx_ms, accept_ms, velocity_ack_ms;
    uint32_t revision;
    ControlReason reason;
    ControlState phase;
    ControlRejectDetail reject;
} ControlStopTrace;
typedef struct {
    uint64_t now_ms, epoch_ns, ros_progress_ms, motion_local_ms, status_local_ms;
    bool ros_online, epoch_valid, uart_connected, wifi_offline;
    uint32_t generation, motion_tick, rear_revision;
    bool rear_ready;
#ifdef ROBOT_GUARDED_MOTION
    uint32_t front_revision,turn_revision;
    bool front_ready,turn_ready;
#endif
    uint16_t flags, faults;
    int16_t speed_left, speed_right, target_left, target_right, duty_left, duty_right;
} ControlView;
typedef struct {
    uint64_t received_ms, stamp_ns;
    double linear[3], angular[3];
    bool base_link;
} ControlCommand;
typedef struct {
    ControlState state;
    ControlReason reason;
    ControlRejectDetail reject_detail;
    int64_t reject_stamp_age_us, reject_rx_age_ms;
    uint32_t session, generation, deadline, stop_revision;
    uint32_t accepted, rejected, velocity_tx, ack_timeouts, ack_rejections;
    uint16_t sequence;
    int16_t v_mm_s, w_mrad_s;
    uint64_t arm_local_ms, arm_epoch_ns, arm_ack_ms, expires_ms, last_stamp_ns;
    uint64_t last_tx_stamp_ns, pending_ms, next_tx_ms, stop_ms, rear_end_ms;
    uint32_t rear_revision;
#ifdef ROBOT_GUARDED_MOTION
    uint32_t direction_revision;
    enum { AXIS_NONE, AXIS_REVERSE, AXIS_FORWARD, AXIS_LEFT } axis;
    bool axis_finished;
#endif
    int64_t epoch_offset_ns;
    uint8_t pending_command, stop_stage, last_ack_reject_command, last_ack_reject_result;
    uint64_t trace_rx_ms, trace_accept_ms, trace_velocity_ack_ms;
    ControlStopTrace trace_stop;
    bool waiting, seen_armed;
} ControlGate;
void ControlGate_Init(ControlGate *g, uint64_t now_ms);
void ControlGate_Stop(ControlGate *g, ControlReason reason, uint64_t now_ms);
bool ControlGate_Arm(ControlGate *g, const ControlView *view, uint32_t session);
bool ControlGate_Command(ControlGate *g, const ControlView *view, const ControlCommand *cmd);
void ControlGate_Ack(ControlGate *g, uint8_t command, uint8_t result, uint64_t now_ms);
size_t ControlGate_Tick(ControlGate *g, const ControlView *view, uint8_t *out, size_t capacity);
const char *ControlGate_StateName(ControlState state);
const char *ControlGate_ReasonName(ControlReason reason);
const char *ControlGate_RejectName(ControlRejectDetail detail);

#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
typedef struct {
    uint8_t data[60];
    bool have;
    uint32_t raw_ms;
    uint64_t sequence, sample_us, received_us;
} TelemetrySample;
typedef struct {
    bool clock_valid, have_info;
    uint8_t info[32];
    uint32_t clock_raw, generation, resets, malformed, duplicates;
    uint64_t clock_extended_ms, anchor_extended_ms, anchor_local_us, last_status_us;
    TelemetrySample status, motion, imu;
} Telemetry;
typedef struct {
    uint64_t sequence[3], stamp_ns[3], cutoff_us;
} TelemetryCursor;
typedef struct {uint64_t stamp_ns; double x,y,qz,qw,v,w;} TelemetryOdom;
typedef struct {uint64_t stamp_ns; double accel[3],gyro[3];} TelemetryImu;
typedef struct {uint64_t stamp_ns; double voltage;} TelemetryBattery;
void Telemetry_Init(Telemetry *t);
void Telemetry_Frame(Telemetry *t,uint8_t command,const uint8_t *p,size_t length,uint64_t received_us);
void Telemetry_Begin(const Telemetry *t,TelemetryCursor *c,uint64_t now_us);
bool Telemetry_Odom(const Telemetry *t,TelemetryCursor *c,uint64_t now_us,int64_t epoch_offset_ns,TelemetryOdom *out);
bool Telemetry_Imu(const Telemetry *t,TelemetryCursor *c,uint64_t now_us,int64_t epoch_offset_ns,TelemetryImu *out);
bool Telemetry_Battery(const Telemetry *t,TelemetryCursor *c,uint64_t now_us,int64_t epoch_offset_ns,TelemetryBattery *out);

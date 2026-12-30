#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct { uint32_t revision; uint64_t valid_until_ms; bool ready, obstacle; } RearLidarView;
#ifdef ROBOT_GUARDED_MOTION
typedef struct {
    uint32_t revision;
    uint64_t good_ms;
    uint8_t clear_sweeps;
    bool sweep_obstacle,obstacle;
} DirectionLidarGuard;
#endif
typedef struct {
    uint8_t bytes[60], used, hits[5], clear_sweeps;
    unsigned samples;
    uint32_t revision;
    uint64_t good_ms;
    bool in_sweep, sweep_obstacle, obstacle;
#ifdef ROBOT_GUARDED_MOTION
    DirectionLidarGuard front,turn;
    uint8_t directional_hits[24];
    uint64_t sweep_start_ms;
#endif
} RearLidarGuard;
void RearLidar_Feed(RearLidarGuard *g,const uint8_t *data,size_t count,uint64_t now);
void RearLidar_Fault(RearLidarGuard *g);
RearLidarView RearLidar_Read(const RearLidarGuard *g,uint64_t now);
#ifdef ROBOT_GUARDED_MOTION
RearLidarView RearLidar_FrontRead(const RearLidarGuard *g,uint64_t now);
RearLidarView RearLidar_TurnRead(const RearLidarGuard *g,uint64_t now);
#endif

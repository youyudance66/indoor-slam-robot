#ifndef ROS_CONTEXT_KEY_H
#define ROS_CONTEXT_KEY_H

#include <stdint.h>

/* A rebuilt RMW context must not inherit a previous context's DDS objects. */
static inline uint32_t RosContextKey_Next(uint32_t previous)
{
    uint32_t next = previous + 1u;
    return next ? next : 1u;
}

#endif

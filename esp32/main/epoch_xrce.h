#pragma once
#include "epoch_sync.h"

/* Result from the most recent rmw_uros_sync_session call on the ROS task. */
EpochReply EpochXrce_LastReply(void);

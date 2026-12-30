#include "ros_probe.h"
#include "ros_target.generated.h"
#include "wifi_probe.h"
#include "ros_messages.h"
#include "agent_probe_xrce.h"
#include "epoch_xrce.h"
#include "control_bridge.h"
#include "control_ros_input.h"
#include "ros_context_key.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/u_int32.h>

typedef struct {
    const char *state;
    uint32_t client_key, sessions, heartbeat_tx, echo_rx, echo_tx;
    uint32_t create_errors, publish_errors, cleanup_errors, agent_losses;
    uint32_t odom_tx, imu_tx, battery_tx, diagnostics_tx, sync_errors;
    uint32_t ping_checks, ping_attempt_failures, ping_failed_checks, ping_retry_recoveries;
    uint32_t last_ping_attempts, last_ping_ms, max_ping_ms;
    uint32_t sync_accepted, sync_unmatched, sync_slow;
    uint64_t last_sync_call_us, last_sync_rtt_us, last_sync_accepted_us;
    const char *sync_result;
    bool epoch_synced;
    int32_t last_error;
} RosReport;

static portMUX_TYPE report_lock = portMUX_INITIALIZER_UNLOCKED;
static RosReport report = {.state = "NOT_STARTED", .sync_result = "NONE"};
static TaskHandle_t ros_task;
static rcl_publisher_t heartbeat_pub, reply_pub;
static rcl_publisher_t telemetry_pub[4];
static RosMessages messages;
static EpochSync epoch_clock;

static void set_state(const char *state, int32_t error)
{
    if(strcmp(state,"CONNECTED"))ControlBridge_Network(false,0,0,(uint64_t)esp_timer_get_time()/1000);
    portENTER_CRITICAL(&report_lock);
    report.state = state;
    report.last_error = error;
    portEXIT_CRITICAL(&report_lock);
}

static void record_cleanup_result(rcl_ret_t rc)
{
    if (rc == RCL_RET_OK) return;
    portENTER_CRITICAL(&report_lock);
    ++report.cleanup_errors;
    report.last_error = rc;
    portEXIT_CRITICAL(&report_lock);
}

static void heartbeat_callback(rcl_timer_t *timer, int64_t last_call)
{
    (void)last_call;
    if (!timer) return;
    std_msgs__msg__UInt32 message = {0};
    message.data = (uint32_t)(esp_timer_get_time() / 1000);
    rcl_ret_t rc = rcl_publish(&heartbeat_pub, &message, NULL);
    portENTER_CRITICAL(&report_lock);
    if (rc == RCL_RET_OK) ++report.heartbeat_tx;
    else { ++report.publish_errors; report.last_error = rc; }
    portEXIT_CRITICAL(&report_lock);
}

static void publish_telemetry(unsigned index,const void *message)
{
    rcl_ret_t rc=rcl_publish(&telemetry_pub[index],message,NULL);
    portENTER_CRITICAL(&report_lock);
    if(rc==RCL_RET_OK){
        if(index==0)++report.odom_tx;
        else if(index==1)++report.imu_tx;
        else if(index==2)++report.battery_tx;
        else ++report.diagnostics_tx;
    }else{++report.publish_errors;report.last_error=rc;}
    portEXIT_CRITICAL(&report_lock);
}
static void synchronize_epoch(void)
{
    const uint64_t start=(uint64_t)esp_timer_get_time();
    const bool ok=rmw_uros_sync_session(EPOCH_SYNC_MAX_US/1000)==RMW_RET_OK;
    const EpochReply sample=EpochXrce_LastReply();
    const uint64_t pre=(uint64_t)esp_timer_get_time();
    const int64_t remote=ok&&sample.status==EPOCH_REPLY_OK?rmw_uros_epoch_nanos():0;
    const uint64_t post=(uint64_t)esp_timer_get_time();
    const bool accepted=EpochSync_Record(&epoch_clock,ok&&sample.status==EPOCH_REPLY_OK,
                                         start,pre,post,remote);
    const char *result=accepted?"ACCEPTED":"INVALID";
    if(sample.status==EPOCH_REPLY_UNMATCHED)result="UNMATCHED";
    else if(sample.status==EPOCH_REPLY_NONE)result="NO_REPLY";
    else if(sample.status==EPOCH_REPLY_SLOW || post-start>EPOCH_SYNC_MAX_US)result="SLOW";
    portENTER_CRITICAL(&report_lock);
    report.sync_result=result;
    report.last_sync_call_us=post-start;
    report.last_sync_rtt_us=sample.rtt_ns/1000;
    if(accepted){++report.sync_accepted;report.last_sync_accepted_us=post;}
    else{
        ++report.sync_errors;
        if(sample.status==EPOCH_REPLY_UNMATCHED)++report.sync_unmatched;
        else if(!strcmp(result,"SLOW"))++report.sync_slow;
    }
    portEXIT_CRITICAL(&report_lock);
}

static void request_callback(const void *input)
{
    if (!input) return;
    /* The diagnostic number has no route to the UART owner. */
    const std_msgs__msg__UInt32 *message = input;
    rcl_ret_t rc = rcl_publish(&reply_pub, message, NULL);
    portENTER_CRITICAL(&report_lock);
    ++report.echo_rx;
    if (rc == RCL_RET_OK) ++report.echo_tx;
    else { ++report.publish_errors; report.last_error = rc; }
    portEXIT_CRITICAL(&report_lock);
}

static void velocity_callback(const void *input)
{
    ControlCommand command;
    ControlRos_Decode(input,(uint64_t)esp_timer_get_time()/1000,&command);
    ControlBridge_Command(&command);
}

static bool check_agent(uint64_t now_ms, uint32_t *seen_checks)
{
    const bool online=AgentProbeXrce_Poll(now_ms);
    const AgentProbe result=AgentProbeXrce_Read();
    if(result.checks==*seen_checks)return online;
    *seen_checks=result.checks;
    portENTER_CRITICAL(&report_lock);
    ++report.ping_checks;
    report.ping_attempt_failures += result.last_failures;
    if (!online) ++report.ping_failed_checks;
    else if (result.last_failures) ++report.ping_retry_recoveries;
    report.last_ping_attempts = result.last_attempts;
    report.last_ping_ms = result.last_elapsed_ms;
    if (result.last_elapsed_ms > report.max_ping_ms) report.max_ping_ms = result.last_elapsed_ms;
    portEXIT_CRITICAL(&report_lock);
    return online;
}

// ROS 任务管理 XRCE 会话和 ROS 消息发布/订阅；硬件电机闭环仍在 STM32 中独立运行。
static void run_ros(void *arg)
{
    (void)arg;
    uint32_t key = esp_random();
    for (;;) {
        AgentProbeXrce_Reset();
        if (!WifiProbe_IsOnline()) {
            set_state("WAIT_WIFI", 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        key = RosContextKey_Next(key);
        portENTER_CRITICAL(&report_lock);
        report.client_key = key;
        portEXIT_CRITICAL(&report_lock);
        rcl_allocator_t allocator = rcl_get_default_allocator();
        rcl_init_options_t options = rcl_get_zero_initialized_init_options();
        rclc_support_t support = {0};
        rcl_node_t node = rcl_get_zero_initialized_node();
        rcl_subscription_t request_sub = rcl_get_zero_initialized_subscription();
        rcl_subscription_t velocity_sub = rcl_get_zero_initialized_subscription();
        geometry_msgs__msg__TwistStamped velocity_message={0};
        rcl_timer_t timer = rcl_get_zero_initialized_timer();
        rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
        std_msgs__msg__UInt32 request = {0};
        bool have_options = false, have_support = false, have_node = false;
        bool have_heartbeat = false, have_reply = false, have_sub = false;
        bool have_timer = false, have_executor = false;
        bool have_velocity=false,have_velocity_message=false;
        unsigned telemetry_count=0;
        bool have_messages=false;
        epoch_clock=(EpochSync){0};
        rcl_ret_t rc = RCL_RET_OK;
        heartbeat_pub = rcl_get_zero_initialized_publisher();
        reply_pub = rcl_get_zero_initialized_publisher();
#define CHECK(call) do { rc = (call); if (rc != RCL_RET_OK) goto create_failed; } while (0)
        CHECK(rcl_init_options_init(&options, allocator));
        have_options = true;
        CHECK(rcl_init_options_set_domain_id(&options, 0));
        rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&options);
        CHECK(rmw_uros_options_set_udp_address(ROS_AGENT_ADDRESS, ROS_AGENT_PORT, rmw_options));
        CHECK(rmw_uros_options_set_client_key(key, rmw_options));
        set_state("WAIT_AGENT", 0);
        if (rmw_uros_ping_agent_options(100, 1, rmw_options) != RMW_RET_OK) goto cleanup;
        set_state("CREATING", 0);
        // ESP32 的 XRCE Client 由上位机 Agent 接入 ROS 图；板间 AA55 帧与这条网络协议相互独立。
        CHECK(rclc_support_init_with_options(&support, 0, NULL, &options, &allocator));
        have_support = true;
        CHECK(rmw_uros_set_context_entity_creation_session_timeout(
            rcl_context_get_rmw_context(&support.context), 1000));
        CHECK(rclc_node_init_default(&node, "control_gateway", "/robot_probe", &support));
        have_node = true;
        CHECK(rclc_publisher_init_best_effort(&heartbeat_pub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "heartbeat"));
        have_heartbeat = true;
        CHECK(rclc_publisher_init_best_effort(&reply_pub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "reply"));
        have_reply = true;
        for(unsigned k=0;k<4;k++)telemetry_pub[k]=rcl_get_zero_initialized_publisher();
        const rosidl_message_type_support_t *types[]={
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs,msg,Odometry),
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,Imu),
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,BatteryState),
            ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs,msg,DiagnosticArray)};
        const char *topics[]={"/odom","/imu/data_raw","/battery_state","/diagnostics"};
        for(unsigned k=0;k<4;k++){
            CHECK(rclc_publisher_init_best_effort(&telemetry_pub[k],&node,types[k],topics[k]));
            ++telemetry_count;
        }
        have_messages=true;
        CHECK(RosMessages_Init(&messages)?RCL_RET_OK:RCL_RET_BAD_ALLOC);
        CHECK(rclc_subscription_init_default(&request_sub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "request"));
        have_sub = true;
        CHECK(ControlRos_InitMessage(&velocity_message)?RCL_RET_OK:RCL_RET_BAD_ALLOC);
        have_velocity_message=true;
        rmw_qos_profile_t velocity_qos=rmw_qos_profile_sensor_data;
        velocity_qos.depth=1;
        velocity_qos.durability=RMW_QOS_POLICY_DURABILITY_VOLATILE;
        CHECK(rclc_subscription_init(&velocity_sub,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs,msg,TwistStamped),"/robot/cmd_vel_stamped",&velocity_qos));
        have_velocity=true;
        CHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(1000), heartbeat_callback));
        have_timer = true;
        CHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
        have_executor = true;
        CHECK(rclc_executor_add_timer(&executor, &timer));
        CHECK(rclc_executor_add_subscription(&executor, &request_sub, &request, request_callback, ON_NEW_DATA));
        CHECK(rclc_executor_add_subscription(&executor,&velocity_sub,&velocity_message,velocity_callback,ON_NEW_DATA));
        if(!AgentProbeXrce_Begin((uint64_t)esp_timer_get_time()/1000)){
            rc=RCL_RET_ERROR;goto create_failed;
        }
        portENTER_CRITICAL(&report_lock);
        ++report.sessions;
        portEXIT_CRITICAL(&report_lock);
        set_state("CONNECTED", 0);
        TelemetrySnapshot snapshot;
        TelemetryBridge_Read(&snapshot);
        TelemetryCursor cursor;
        Telemetry_Begin(&snapshot.telemetry,&cursor,(uint64_t)esp_timer_get_time());
        bool was_linked=false;
        uint32_t generation=snapshot.telemetry.generation;
        uint64_t last_sync_try=0,last_diagnostic=0;
        uint32_t last_stop_revision=0;
        uint64_t last_stop_publish=0;
        unsigned stop_repeats=0;
        uint32_t seen_ping_checks=0;
        while (WifiProbe_IsOnline()) {
            rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
            if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT) break;
            if(!check_agent((uint64_t)esp_timer_get_time()/1000,&seen_ping_checks)){
                rc=RCL_RET_ERROR;break;
            }
            uint64_t now_us=(uint64_t)esp_timer_get_time();
            if(EpochSync_ShouldAttempt(&epoch_clock,now_us,last_sync_try)){
                last_sync_try=now_us;synchronize_epoch();now_us=(uint64_t)esp_timer_get_time();
            }
            const uint64_t valid_until_ms=epoch_clock.valid_until_us/1000;
            const bool synced=now_us/1000<valid_until_ms;
            const int64_t epoch_offset_ns=synced?epoch_clock.offset_ns:0;
            /* Match the old blocking check's progress lease: publishing may continue,
               but an unconfirmed probe must not refresh the 200ms control watchdog. */
            if(!AgentProbeXrce_Pending())
                ControlBridge_Network(true,synced?valid_until_ms:0,epoch_offset_ns,now_us/1000);
            portENTER_CRITICAL(&report_lock);report.epoch_synced=synced;portEXIT_CRITICAL(&report_lock);
            TelemetryBridge_Read(&snapshot);
            if(!snapshot.connected||!was_linked||generation!=snapshot.telemetry.generation){
                Telemetry_Begin(&snapshot.telemetry,&cursor,now_us);
                generation=snapshot.telemetry.generation;
            }else if(synced){
                TelemetryOdom odom;TelemetryImu imu;TelemetryBattery battery;
                if(Telemetry_Odom(&snapshot.telemetry,&cursor,now_us,epoch_offset_ns,&odom)){RosMessages_Odom(&messages,&odom);publish_telemetry(0,&messages.odom);}
                if(Telemetry_Imu(&snapshot.telemetry,&cursor,now_us,epoch_offset_ns,&imu)){RosMessages_Imu(&messages,&imu);publish_telemetry(1,&messages.imu);}
                if(Telemetry_Battery(&snapshot.telemetry,&cursor,now_us,epoch_offset_ns,&battery)){RosMessages_Battery(&messages,&battery);publish_telemetry(2,&messages.battery);}
            }
            was_linked=snapshot.connected;
            if(now_us-last_diagnostic>=1000000ULL){
                RosMessages_Diagnostics(&messages,&snapshot,now_us,epoch_offset_ns,synced);
                if(synced && snapshot.connected){
                    WheelTrace trace;TelemetryBridge_ReadWheels(&trace);
                    if(trace.generation==snapshot.telemetry.generation)
                        RosMessages_Wheels(&messages,&trace,(uint64_t)esp_timer_get_time(),epoch_offset_ns);
                }
                publish_telemetry(3,&messages.diagnostics);last_diagnostic=now_us;
            }
            if(synced){
                ControlStopTrace trace;ControlBridge_ReadStopTrace(&trace);
                if(trace.revision && trace.revision!=last_stop_revision){
                    last_stop_revision=trace.revision;stop_repeats=3;last_stop_publish=0;
                }
                if(stop_repeats && (!last_stop_publish || now_us-last_stop_publish>=1000000ULL)){
                    RosStopDiagnostic record;
                    if(RosMessages_StopDiagnostic(&record,&messages,trace,now_us,epoch_offset_ns)){
                        publish_telemetry(3,&record.message);--stop_repeats;last_stop_publish=now_us;
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        portENTER_CRITICAL(&report_lock);
        ++report.agent_losses;
        portEXIT_CRITICAL(&report_lock);
        set_state("DISCONNECTED", rc);
        goto cleanup;
create_failed:
        portENTER_CRITICAL(&report_lock);
        ++report.create_errors;
        portEXIT_CRITICAL(&report_lock);
        set_state("CREATE_ERROR", rc);
cleanup:
        AgentProbeXrce_Reset();
        ControlBridge_Network(false,0,0,(uint64_t)esp_timer_get_time()/1000);
        /* This task owns every ROS entity; the UART loop never waits here. */
        if (have_support) record_cleanup_result(rmw_uros_set_context_entity_destroy_session_timeout(
            rcl_context_get_rmw_context(&support.context), 0));
        if (have_executor) record_cleanup_result(rclc_executor_fini(&executor));
        if (have_timer) record_cleanup_result(rcl_timer_fini(&timer));
        if (have_sub) record_cleanup_result(rcl_subscription_fini(&request_sub, &node));
        if (have_velocity) record_cleanup_result(rcl_subscription_fini(&velocity_sub,&node));
        if (have_velocity_message) geometry_msgs__msg__TwistStamped__fini(&velocity_message);
        for(unsigned k=0;k<telemetry_count;k++)record_cleanup_result(rcl_publisher_fini(&telemetry_pub[k],&node));
        if(have_messages)RosMessages_Fini(&messages);
        portENTER_CRITICAL(&report_lock);report.epoch_synced=false;portEXIT_CRITICAL(&report_lock);
        if (have_reply) record_cleanup_result(rcl_publisher_fini(&reply_pub, &node));
        if (have_heartbeat) record_cleanup_result(rcl_publisher_fini(&heartbeat_pub, &node));
        if (have_node) record_cleanup_result(rcl_node_fini(&node));
        if (have_support) record_cleanup_result(rclc_support_fini(&support));
        if (have_options) record_cleanup_result(rcl_init_options_fini(&options));
        rcl_reset_error();
        vTaskDelay(pdMS_TO_TICKS(1000));
#undef CHECK
    }
}

bool RosProbe_Start(void)
{
    return xTaskCreatePinnedToCore(run_ros, "ros_probe", 20480, NULL, 2,
                                   &ros_task, 1) == pdPASS;
}

void RosProbe_Report(uint32_t now)
{
    portENTER_CRITICAL(&report_lock);
    RosReport copy = report;
    portEXIT_CRITICAL(&report_lock);
    printf("ROS_LINK: {\"uptime_ms\":%" PRIu32 ",\"state\":\"%s\","
           "\"agent\":\"%s:%s\",\"client_key\":%" PRIu32 ","
           "\"sessions\":%" PRIu32 ",\"heartbeat_tx\":%" PRIu32 ","
           "\"echo_rx\":%" PRIu32 ",\"echo_tx\":%" PRIu32 ","
           "\"create_errors\":%" PRIu32 ",\"publish_errors\":%" PRIu32 ","
           "\"cleanup_errors\":%" PRIu32 ","
           "\"agent_losses\":%" PRIu32 ",\"last_error\":%" PRId32 ","
           "\"odom_tx\":%" PRIu32 ",\"imu_tx\":%" PRIu32 ",\"battery_tx\":%" PRIu32 ","
           "\"diagnostics_tx\":%" PRIu32 ",\"sync_errors\":%" PRIu32 ",\"epoch_synced\":%s,"
           "\"sync_result\":\"%s\",\"sync_accepted\":%" PRIu32 ","
           "\"sync_unmatched\":%" PRIu32 ",\"sync_slow\":%" PRIu32 ","
           "\"last_sync_call_us\":%" PRIu64 ",\"last_sync_rtt_us\":%" PRIu64 ","
           "\"last_sync_accepted_us\":%" PRIu64 ","
           "\"ping_checks\":%" PRIu32 ",\"ping_attempt_failures\":%" PRIu32 ","
           "\"ping_failed_checks\":%" PRIu32 ",\"ping_retry_recoveries\":%" PRIu32 ","
           "\"last_ping_attempts\":%" PRIu32 ",\"last_ping_ms\":%" PRIu32 ",\"max_ping_ms\":%" PRIu32 ","
           "\"free_heap_bytes\":%" PRIu32 ",\"network_motion_commands\":true}\n",
           now, copy.state, ROS_AGENT_ADDRESS, ROS_AGENT_PORT, copy.client_key,
           copy.sessions, copy.heartbeat_tx, copy.echo_rx, copy.echo_tx,
           copy.create_errors, copy.publish_errors, copy.cleanup_errors,
           copy.agent_losses, copy.last_error,
           copy.odom_tx,copy.imu_tx,copy.battery_tx,copy.diagnostics_tx,copy.sync_errors,copy.epoch_synced?"true":"false",
           copy.sync_result,copy.sync_accepted,copy.sync_unmatched,copy.sync_slow,
           copy.last_sync_call_us,copy.last_sync_rtt_us,copy.last_sync_accepted_us,
           copy.ping_checks, copy.ping_attempt_failures, copy.ping_failed_checks, copy.ping_retry_recoveries,
           copy.last_ping_attempts, copy.last_ping_ms, copy.max_ping_ms,
           esp_get_free_heap_size());
}

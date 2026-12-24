#include "uros_app.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include "cubemx_transport.h"
#include "motor_ctrl.h"

#include <geometry_msgs/msg/twist.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int16_multi_array.h>
#include <std_msgs/msg/int32_multi_array.h>

#define UROS_RANGE_COUNT          3U
#define UROS_PING_PERIOD_MS       2000U
#define UROS_RECONNECT_DELAY_MS   500U
#define UROS_MAX_PUB_ERRORS       25U
#define UROS_SLOW_TOPIC_DIV       3U /* ticks/pwm every 3rd IMU sample (~17 Hz) */
#define UROS_PING_TIMEOUT_MS      400
#define UROS_PING_ATTEMPTS        3
#define UROS_MAX_PING_MISSES      3U
#define UROS_RANGE_MIN_M          0.02f
#define UROS_RANGE_MAX_M          3.50f
#define UROS_RANGE_FOV_RAD        0.26f

#define RCCHECK(fn)                                                          \
    do {                                                                     \
        rcl_ret_t temp_rc = (fn);                                            \
        if ((temp_rc) != RCL_RET_OK) {                                       \
            printf("[uROS] RCCHECK failed (%d) at %s:%d\r\n",                \
                   (int)temp_rc, __FILE__, __LINE__);                        \
            return false;                                                    \
        }                                                                    \
    } while (0)

#define RCSOFTCHECK(fn)                                                      \
    do {                                                                     \
        rcl_ret_t temp_rc = (fn);                                            \
        if ((temp_rc) != RCL_RET_OK) {                                       \
            printf("[uROS] Publish/spin warn (%d) at %s:%d\r\n",             \
                   (int)temp_rc, __FILE__, __LINE__);                        \
        }                                                                    \
    } while (0)

extern UART_HandleTypeDef huart1;

typedef enum {
    UROS_WAITING_AGENT = 0,
    UROS_AGENT_AVAILABLE,
    UROS_AGENT_CONNECTED,
    UROS_AGENT_DISCONNECTED
} uros_agent_state_t;

/* Cross-task shared telemetry state (protected by FreeRTOS critical section) */
static uros_sensor_snapshot_t s_shared_snap;
static volatile bool s_range_pending[UROS_RANGE_COUNT] = {false, false, false};
static float s_range_values[UROS_RANGE_COUNT] = {0.0f, 0.0f, 0.0f};

/* micro-ROS entities */
static rcl_allocator_t s_allocator;
static rclc_support_t s_support;
static rcl_node_t s_node;
static rclc_executor_t s_executor;

static rcl_publisher_t s_pub_imu;
static rcl_publisher_t s_pub_ticks;
static rcl_publisher_t s_pub_pwm;
static rcl_publisher_t s_pub_range[UROS_RANGE_COUNT];

static rcl_subscription_t s_sub_cmd_vel;
static rcl_subscription_t s_sub_estop;

/* Static ROS message structs and backing buffers (zero heap fragmentation) */
static sensor_msgs__msg__Imu s_imu_msg;
static std_msgs__msg__Int32MultiArray s_ticks_msg;
static std_msgs__msg__Int16MultiArray s_pwm_msg;
static sensor_msgs__msg__Range s_range_msg[UROS_RANGE_COUNT];
static geometry_msgs__msg__Twist s_cmd_vel_msg;
static std_msgs__msg__Bool s_estop_msg;

static int32_t s_wheel_ticks_buf[4] = {0, 0, 0, 0};
static int16_t s_pwm_fb_buf[2] = {0, 0};

static char s_imu_frame_id[] = "imu_link";
static char s_range_frame_front[] = "us_front_link";
static char s_range_frame_left[] = "us_left_link";
static char s_range_frame_right[] = "us_right_link";

static bool s_time_synced = false;

static void fill_header_stamp(builtin_interfaces__msg__Time *stamp)
{
    if (s_time_synced) {
        int64_t ns = rmw_uros_epoch_nanos();
        if (ns > 0) {
            stamp->sec = (int32_t)(ns / 1000000000LL);
            stamp->nanosec = (uint32_t)(ns % 1000000000LL);
            return;
        }
    }
    uint32_t ms = HAL_GetTick();
    stamp->sec = (int32_t)(ms / 1000U);
    stamp->nanosec = (uint32_t)((ms % 1000U) * 1000000U);
}

static void init_static_messages(void)
{
    memset(&s_imu_msg, 0, sizeof(s_imu_msg));
    s_imu_msg.header.frame_id.data = s_imu_frame_id;
    s_imu_msg.header.frame_id.size = sizeof(s_imu_frame_id) - 1U;
    s_imu_msg.header.frame_id.capacity = sizeof(s_imu_frame_id);
    s_imu_msg.orientation.w = 1.0;
    s_imu_msg.orientation_covariance[0] = -1.0;

    memset(&s_ticks_msg, 0, sizeof(s_ticks_msg));
    s_ticks_msg.data.data = s_wheel_ticks_buf;
    s_ticks_msg.data.size = 4U;
    s_ticks_msg.data.capacity = 4U;

    memset(&s_pwm_msg, 0, sizeof(s_pwm_msg));
    s_pwm_msg.data.data = s_pwm_fb_buf;
    s_pwm_msg.data.size = 2U;
    s_pwm_msg.data.capacity = 2U;

    char *range_frames[UROS_RANGE_COUNT] = {
        s_range_frame_front,
        s_range_frame_left,
        s_range_frame_right
    };
    size_t range_caps[UROS_RANGE_COUNT] = {
        sizeof(s_range_frame_front),
        sizeof(s_range_frame_left),
        sizeof(s_range_frame_right)
    };

    for (uint8_t i = 0U; i < UROS_RANGE_COUNT; ++i) {
        memset(&s_range_msg[i], 0, sizeof(s_range_msg[i]));
        s_range_msg[i].header.frame_id.data = range_frames[i];
        s_range_msg[i].header.frame_id.size = range_caps[i] - 1U;
        s_range_msg[i].header.frame_id.capacity = range_caps[i];
        s_range_msg[i].radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
        s_range_msg[i].field_of_view = UROS_RANGE_FOV_RAD;
        s_range_msg[i].min_range = UROS_RANGE_MIN_M;
        s_range_msg[i].max_range = UROS_RANGE_MAX_M;
    }

    memset(&s_cmd_vel_msg, 0, sizeof(s_cmd_vel_msg));
    memset(&s_estop_msg, 0, sizeof(s_estop_msg));
}

static void cmd_vel_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    if (msg == NULL) {
        return;
    }
    motor_ctrl_set_cmd_vel((float)msg->linear.x, (float)msg->angular.z);
}

static void estop_callback(const void *msgin)
{
    const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
    if (msg == NULL) {
        return;
    }
    motor_ctrl_set_estop(msg->data);
    printf("[uROS] E-stop %s\r\n", msg->data ? "ENGAGED (PB5=LOW)" : "CLEARED");
}

static bool create_entities(void)
{
    memset(&s_support, 0, sizeof(s_support));
    memset(&s_node, 0, sizeof(s_node));
    memset(&s_executor, 0, sizeof(s_executor));
    memset(&s_pub_imu, 0, sizeof(s_pub_imu));
    memset(&s_pub_ticks, 0, sizeof(s_pub_ticks));
    memset(&s_pub_pwm, 0, sizeof(s_pub_pwm));
    memset(s_pub_range, 0, sizeof(s_pub_range));
    memset(&s_sub_cmd_vel, 0, sizeof(s_sub_cmd_vel));
    memset(&s_sub_estop, 0, sizeof(s_sub_estop));

    init_static_messages();
    s_allocator = rcl_get_default_allocator();

    RCCHECK(rclc_support_init(&s_support, 0, NULL, &s_allocator));
    RCCHECK(rclc_node_init_default(&s_node, "stm32_rover_node", "", &s_support));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_imu,
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "/imu/data_raw"));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_ticks,
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
        "/wheel_ticks"));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_pwm,
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray),
        "/motors/pwm_feedback"));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_range[0],
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
        "/range/front"));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_range[1],
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
        "/range/left"));

    RCCHECK(rclc_publisher_init_best_effort(
        &s_pub_range[2],
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
        "/range/right"));

    RCCHECK(rclc_subscription_init_best_effort(
        &s_sub_cmd_vel,
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"));

    RCCHECK(rclc_subscription_init_default(
        &s_sub_estop,
        &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "/robot/estop"));

    RCCHECK(rclc_executor_init(&s_executor, &s_support.context, 2U, &s_allocator));
    RCCHECK(rclc_executor_add_subscription(
        &s_executor, &s_sub_cmd_vel, &s_cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(
        &s_executor, &s_sub_estop, &s_estop_msg, &estop_callback, ON_NEW_DATA));

    return true;
}

static void destroy_entities(void)
{
    rcl_ret_t rc = rclc_executor_fini(&s_executor);
    rc |= rcl_subscription_fini(&s_sub_cmd_vel, &s_node);
    rc |= rcl_subscription_fini(&s_sub_estop, &s_node);
    rc |= rcl_publisher_fini(&s_pub_imu, &s_node);
    rc |= rcl_publisher_fini(&s_pub_ticks, &s_node);
    rc |= rcl_publisher_fini(&s_pub_pwm, &s_node);
    for (uint8_t i = 0U; i < UROS_RANGE_COUNT; ++i) {
        rc |= rcl_publisher_fini(&s_pub_range[i], &s_node);
    }
    rc |= rcl_node_fini(&s_node);
    rc |= rclc_support_fini(&s_support);
    (void)rc;
}

void uros_app_update_sensors(const uros_sensor_snapshot_t *snap)
{
    if (snap == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    s_shared_snap = *snap;
    taskEXIT_CRITICAL();
}

void uros_app_notify_range(uint8_t sensor_idx, float range_m)
{
    if (sensor_idx >= UROS_RANGE_COUNT) {
        return;
    }
    taskENTER_CRITICAL();
    s_range_values[sensor_idx] = range_m;
    s_range_pending[sensor_idx] = true;
    taskEXIT_CRITICAL();
}

void uros_app_run(void)
{
    printf("[uROS] Transport init (USART1 460800 HDLC)\r\n");

    rmw_uros_set_custom_transport(
        false,
        &huart1,
        cubemx_transport_open,
        cubemx_transport_close,
        cubemx_transport_write,
        cubemx_transport_read);

    motor_ctrl_set_agent_connected(false);

    uros_agent_state_t state = UROS_WAITING_AGENT;
    uint32_t last_seq = 0U;
    uint32_t last_ping_ms = 0U;
    uint32_t pub_err_streak = 0U;
    uint32_t ping_misses = 0U;
    uint32_t slow_div = 0U;

    for (;;) {
        switch (state) {
        case UROS_WAITING_AGENT:
            if (rmw_uros_ping_agent(100, 3) == RMW_RET_OK) {
                printf("[uROS] Agent ping OK\r\n");
                state = UROS_AGENT_AVAILABLE;
            } else {
                osDelay(UROS_RECONNECT_DELAY_MS);
            }
            break;

        case UROS_AGENT_AVAILABLE:
            if (create_entities()) {
                s_time_synced = (rmw_uros_sync_session(1000) == RMW_RET_OK);
                taskENTER_CRITICAL();
                last_seq = s_shared_snap.seq;
                for (uint8_t i = 0U; i < UROS_RANGE_COUNT; ++i) {
                    s_range_pending[i] = false;
                }
                taskEXIT_CRITICAL();

                pub_err_streak = 0U;
                ping_misses = 0U;
                last_ping_ms = HAL_GetTick();
                motor_ctrl_set_agent_connected(true);
                printf("[uROS] Agent connected (time_synced=%d)\r\n", s_time_synced ? 1 : 0);
                state = UROS_AGENT_CONNECTED;
            } else {
                printf("[uROS] Entity init failed; resetting\r\n");
                state = UROS_AGENT_DISCONNECTED;
            }
            break;

        case UROS_AGENT_CONNECTED: {
            RCSOFTCHECK(rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(5)));

            uros_sensor_snapshot_t local_snap;
            bool has_new_imu = false;
            bool range_ready[UROS_RANGE_COUNT];
            float range_local[UROS_RANGE_COUNT];

            taskENTER_CRITICAL();
            local_snap = s_shared_snap;
            if (local_snap.seq != last_seq) {
                has_new_imu = true;
                last_seq = local_snap.seq;
            }
            for (uint8_t i = 0U; i < UROS_RANGE_COUNT; ++i) {
                range_ready[i] = s_range_pending[i];
                if (range_ready[i]) {
                    range_local[i] = s_range_values[i];
                    s_range_pending[i] = false;
                } else {
                    range_local[i] = 0.0f;
                }
            }
            taskEXIT_CRITICAL();

            if (has_new_imu) {
                builtin_interfaces__msg__Time stamp;
                fill_header_stamp(&stamp);

                s_imu_msg.header.stamp = stamp;
                s_imu_msg.linear_acceleration.x = (double)local_snap.ax;
                s_imu_msg.linear_acceleration.y = (double)local_snap.ay;
                s_imu_msg.linear_acceleration.z = (double)local_snap.az;
                s_imu_msg.angular_velocity.x = (double)local_snap.gx;
                s_imu_msg.angular_velocity.y = (double)local_snap.gy;
                s_imu_msg.angular_velocity.z = (double)local_snap.gz;

                if (rcl_publish(&s_pub_imu, &s_imu_msg, NULL) != RCL_RET_OK) {
                    ++pub_err_streak;
                } else {
                    pub_err_streak = 0U;
                }

                if (++slow_div >= UROS_SLOW_TOPIC_DIV) {
                    slow_div = 0U;

                    for (uint8_t w = 0U; w < 4U; ++w) {
                        s_wheel_ticks_buf[w] = local_snap.ticks[w];
                    }
                    if (rcl_publish(&s_pub_ticks, &s_ticks_msg, NULL) != RCL_RET_OK) {
                        ++pub_err_streak;
                    } else {
                        pub_err_streak = 0U;
                    }

                    s_pwm_fb_buf[0] = local_snap.pwm_l;
                    s_pwm_fb_buf[1] = local_snap.pwm_r;
                    if (rcl_publish(&s_pub_pwm, &s_pwm_msg, NULL) != RCL_RET_OK) {
                        ++pub_err_streak;
                    } else {
                        pub_err_streak = 0U;
                    }
                }
            }

            for (uint8_t i = 0U; i < UROS_RANGE_COUNT; ++i) {
                if (range_ready[i]) {
                    fill_header_stamp(&s_range_msg[i].header.stamp);
                    s_range_msg[i].range = range_local[i];
                    if (rcl_publish(&s_pub_range[i], &s_range_msg[i], NULL) != RCL_RET_OK) {
                        ++pub_err_streak;
                    } else {
                        pub_err_streak = 0U;
                    }
                }
            }

            uint32_t now_ms = HAL_GetTick();
            if (pub_err_streak >= UROS_MAX_PUB_ERRORS) {
                printf("[uROS] Publish error streak; disconnecting\r\n");
                state = UROS_AGENT_DISCONNECTED;
            } else if ((uint32_t)(now_ms - last_ping_ms) >= UROS_PING_PERIOD_MS) {
                last_ping_ms = now_ms;
                if (rmw_uros_ping_agent(UROS_PING_TIMEOUT_MS, UROS_PING_ATTEMPTS) == RMW_RET_OK) {
                    ping_misses = 0U;
                } else if (++ping_misses >= UROS_MAX_PING_MISSES) {
                    printf("[uROS] Agent ping lost (%lu misses)\r\n", (unsigned long)ping_misses);
                    state = UROS_AGENT_DISCONNECTED;
                }
            }

            osDelay(1U);
            break;
        }

        case UROS_AGENT_DISCONNECTED:
        default:
            motor_ctrl_set_agent_connected(false);
            destroy_entities();
            s_time_synced = false;
            printf("[uROS] Agent disconnected; motors safe (PB5=LOW)\r\n");
            osDelay(UROS_RECONNECT_DELAY_MS);
            state = UROS_WAITING_AGENT;
            break;
        }
    }
}

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os2.h"

#include "encoders.h"
#include "motor_ctrl.h"
#include "mpu6050.h"
#include "ultrasonic.h"
#include "uros_app.h"

static osThreadId_t micro_ros_taskHandle = NULL;
static const osThreadAttr_t micro_ros_task_attributes = {
  .name = "micro_ros_task",
  .stack_size = 3000U * 4U,
  .priority = (osPriority_t)osPriorityNormal,
};

static osThreadId_t sensor_ctrl_taskHandle = NULL;
static const osThreadAttr_t sensor_ctrl_task_attributes = {
  .name = "sensor_ctrl_task",
  .stack_size = 1024U * 4U,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

static void StartMicroRosTask(void *argument);
static void StartSensorCtrlTask(void *argument);
void MX_FREERTOS_Init(void);

void MX_FREERTOS_Init(void)
{
  micro_ros_taskHandle = osThreadNew(StartMicroRosTask, NULL, &micro_ros_task_attributes);
  sensor_ctrl_taskHandle = osThreadNew(StartSensorCtrlTask, NULL, &sensor_ctrl_task_attributes);

  if ((micro_ros_taskHandle == NULL) || (sensor_ctrl_taskHandle == NULL))
  {
    Error_Handler();
  }
}

static void StartMicroRosTask(void *argument)
{
  (void)argument;
  uros_app_run();

  for (;;)
  {
    osDelay(1000U);
  }
}

static void StartSensorCtrlTask(void *argument)
{
  (void)argument;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xPeriod = pdMS_TO_TICKS(10U);
  uint32_t seq = 0U;

  for (;;)
  {
    vTaskDelayUntil(&xLastWakeTime, xPeriod);
    uint32_t now_ms = HAL_GetTick();

    int16_t pwm_l = 0;
    int16_t pwm_r = 0;
    motor_ctrl_get_feedback(&pwm_l, &pwm_r);

    mpu6050_sample_t imu_50hz = {0};
    float gz_100hz = 0.0f;
    bool imu_ready_50hz = mpu6050_step_100hz(now_ms, pwm_l, pwm_r, &imu_50hz, &gz_100hz);

    uint8_t us_idx = 0U;
    float us_dist = 0.0f;
    if (ultrasonic_step_10ms(now_ms, &us_idx, &us_dist))
    {
      uros_app_notify_range(us_idx, us_dist);
    }

    motor_ctrl_step_10ms(now_ms, gz_100hz, mpu6050_is_calibrated() && mpu6050_is_healthy());

    if (imu_ready_50hz)
    {
      uros_sensor_snapshot_t snap;
      snap.ax = imu_50hz.ax;
      snap.ay = imu_50hz.ay;
      snap.az = imu_50hz.az;
      snap.gx = imu_50hz.gx;
      snap.gy = imu_50hz.gy;
      snap.gz = imu_50hz.gz;
      encoders_get_ticks(snap.ticks);
      motor_ctrl_get_feedback(&snap.pwm_l, &snap.pwm_r);
      snap.seq = ++seq;
      uros_app_update_sensors(&snap);
    }
  }
}

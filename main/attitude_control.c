// attitude_control.c
// MPU6050 姿态估计（互补滤波），不做电机控制。
//
// 新底盘重心在轮轴下方，车体绕轮轴是“悬挂摆”：重力本身会把车体扶正。
// 因此这里只提供可靠的姿态量：
//   - pitch：车体前倾角（正值 = 向车头方向倒）
//   - pitch_rate：俯仰角速度（遥测/调试用）
//   - yaw_rate：偏航角速度（转向闭环用；+Z 逆时针，左转为正）
// 旧版里“速度外环 → 期望俯仰角 → 姿态 PD”的倒立摆控制已删除。
#include "attitude_control.h"
#include "control_config.h"
#include "mpu6050.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "Attitude";

#define RAD_TO_DEG (57.29577951308232f)

/* 绝对姿态（相对重力，已做传感器安装旋转修正） */
static float s_roll_abs_deg  = 0.0f;
static float s_pitch_abs_deg = 0.0f;

/* 零位偏置：安装误差 / 小角度 trim，静止时自动学习 */
static float s_roll_offset_deg  = 0.0f;
static float s_pitch_offset_deg = 0.0f;

static float s_pitch_rate_dps = 0.0f;
static float s_yaw_rate_dps   = 0.0f;

static int64_t s_last_us = 0;
static bool    s_valid   = false;

/* 静止调零状态 */
static float s_cal_last_pitch_deg = 0.0f;
static float s_cal_last_roll_deg  = 0.0f;
static int   s_cal_stable_ticks   = 0;

static void accel_to_angles(float ax, float ay, float az,
                            float *roll_acc, float *pitch_acc)
{
    *roll_acc  = atan2f(ay, az) * RAD_TO_DEG;
    *pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

bool attitude_init(void)
{
    s_valid = false;
    s_roll_abs_deg = s_pitch_abs_deg = 0.0f;
    s_roll_offset_deg = s_pitch_offset_deg = 0.0f;
    s_pitch_rate_dps = s_yaw_rate_dps = 0.0f;
    s_cal_stable_ticks = 0;

    if (!mpu6050_is_ready()) {
        ESP_LOGE(TAG, "MPU6050 not ready, attitude estimator disabled");
        return false;
    }

    /* 陀螺仪零偏校准期间必须静止（约 0.6s） */
    mpu6050_calibrate_gyro();
    vTaskDelay(pdMS_TO_TICKS(50));

    float ax, ay, az, gx, gy, gz;
    if (!mpu6050_read_all(&ax, &ay, &az, &gx, &gy, &gz)) {
        ESP_LOGE(TAG, "Initial IMU read failed");
        return false;
    }

    float roll_acc, pitch_acc;
    accel_to_angles(ax, ay, az, &roll_acc, &pitch_acc);
    s_roll_abs_deg  = roll_acc;
    s_pitch_abs_deg = pitch_acc;
    s_cal_last_pitch_deg = pitch_acc;
    s_cal_last_roll_deg  = roll_acc;

    s_last_us = esp_timer_get_time();
    s_valid = true;

    ESP_LOGI(TAG, "Attitude ready: pitch=%.2f roll=%.2f (comp alpha=%.3f)",
             s_pitch_abs_deg, s_roll_abs_deg, IMU_COMP_FILTER_ALPHA);
    return true;
}

bool attitude_update(void)
{
    if (!s_valid) return false;

    float ax, ay, az, gx, gy, gz;
    if (!mpu6050_read_all(&ax, &ay, &az, &gx, &gy, &gz)) {
        return false;
    }

    const int64_t now_us = esp_timer_get_time();
    float dt = (float)(now_us - s_last_us) * 1e-6f;
    s_last_us = now_us;
    if (dt <= 0.0f) return true;
    if (dt > 0.10f) dt = CONTROL_PERIOD_MS * 0.001f;   // 任务被长时间阻塞时不外推

    float roll_acc, pitch_acc;
    accel_to_angles(ax, ay, az, &roll_acc, &pitch_acc);

    const float alpha = IMU_COMP_FILTER_ALPHA;
    s_roll_abs_deg  = alpha * (s_roll_abs_deg  + gx * dt) + (1.0f - alpha) * roll_acc;
    s_pitch_abs_deg = alpha * (s_pitch_abs_deg + gy * dt) + (1.0f - alpha) * pitch_acc;

    /* 角速度低通：俯仰角速度作遥测，偏航角速度进转向环 */
    s_pitch_rate_dps += IMU_PITCH_RATE_LPF_ALPHA * (gy - s_pitch_rate_dps);
    s_yaw_rate_dps   += IMU_YAW_RATE_LPF_ALPHA   * (gz - s_yaw_rate_dps);

    if (!isfinite(s_pitch_abs_deg) || !isfinite(s_roll_abs_deg) ||
        !isfinite(s_pitch_rate_dps) || !isfinite(s_yaw_rate_dps)) {
        ESP_LOGE(TAG, "Non-finite attitude, invalidating estimator");
        s_valid = false;
        return false;
    }

    return true;
}

void attitude_get_angles(float *pitch_deg, float *roll_deg)
{
    if (pitch_deg) *pitch_deg = s_pitch_abs_deg - s_pitch_offset_deg;
    if (roll_deg)  *roll_deg  = s_roll_abs_deg  - s_roll_offset_deg;
}

float attitude_get_pitch_rate_dps(void)
{
    return s_pitch_rate_dps;
}

float attitude_get_yaw_rate_dps(void)
{
    return s_yaw_rate_dps;
}

void attitude_level_calibrate(bool allow)
{
    if (!allow || !s_valid) {
        s_cal_stable_ticks = 0;
        s_cal_last_pitch_deg = s_pitch_abs_deg;
        s_cal_last_roll_deg  = s_roll_abs_deg;
        return;
    }

    /* 只在接近竖直且角速度很小时学习零位，防止被拿起/侧放时误调零 */
    if (fabsf(s_pitch_abs_deg) > IMU_LEVEL_CAL_MAX_TILT_DEG ||
        fabsf(s_roll_abs_deg)  > IMU_LEVEL_CAL_MAX_TILT_DEG ||
        fabsf(s_pitch_rate_dps) > 2.0f) {
        s_cal_stable_ticks = 0;
        s_cal_last_pitch_deg = s_pitch_abs_deg;
        s_cal_last_roll_deg  = s_roll_abs_deg;
        return;
    }

    if (fabsf(s_pitch_abs_deg - s_cal_last_pitch_deg) < IMU_LEVEL_CAL_ANGLE_EPS_DEG &&
        fabsf(s_roll_abs_deg  - s_cal_last_roll_deg)  < IMU_LEVEL_CAL_ANGLE_EPS_DEG) {
        if (s_cal_stable_ticks < IMU_LEVEL_CAL_STABLE_TICKS) s_cal_stable_ticks++;
    } else {
        s_cal_stable_ticks = 0;
    }
    s_cal_last_pitch_deg = s_pitch_abs_deg;
    s_cal_last_roll_deg  = s_roll_abs_deg;

    if (s_cal_stable_ticks >= IMU_LEVEL_CAL_STABLE_TICKS) {
        /* 稳定足够久：把当前姿态记为竖直零位（只做很小的安装误差修正） */
        float dp = s_pitch_abs_deg - s_pitch_offset_deg;
        float dr = s_roll_abs_deg  - s_roll_offset_deg;
        if (fabsf(dp) > 0.05f || fabsf(dr) > 0.05f) {
            ESP_LOGD(TAG, "Level zero updated: pitch %.2f -> %.2f, roll %.2f -> %.2f",
                     s_pitch_offset_deg, s_pitch_abs_deg,
                     s_roll_offset_deg, s_roll_abs_deg);
            s_pitch_offset_deg = s_pitch_abs_deg;
            s_roll_offset_deg  = s_roll_abs_deg;
        }
        /* 保持计数上限，静止期间持续跟随缓慢漂移 */
        s_cal_stable_ticks = IMU_LEVEL_CAL_STABLE_TICKS;
    }
}

bool attitude_is_valid(void)
{
    return s_valid;
}

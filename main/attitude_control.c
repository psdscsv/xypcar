// attitude_control.c
#include "attitude_control.h"
#include "mpu6050.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include "encoder.h"
#include "led_manager.h"

static const char *TAG = "AttCtrl";

#define FILTER_ALPHA 0.96f

// 姿态内环 PD 默认参数
#define PITCH_P_DEFAULT 2.2f
#define PITCH_D_DEFAULT 0.1f

// 线速度外环 PI 默认参数
#define SPEED_KP_DEFAULT 25.0f   /* 原 14，提速响应 */
#define SPEED_KI_DEFAULT 12.0f   /* 原 6，消除稳态误差 */

// 偏航角速度外环 P 默认参数
#define YAW_RATE_KP_DEFAULT 0.25f

/* 速度积分清零阈值（m/s）：目标速度小于 2% 满量程时清积分 */
#define SPEED_ZERO_THRESHOLD 0.02f

/* 速度反馈滤波（抑制空闲平衡时的轮子高频颤动）
 * 20ms 采样窗口下，编码器 1 个脉冲对应约 0.114 m/s，
 * 直接送入速度环（kp=25）会把量化噪声放大成大幅 pitch 目标抖动。
 * 一阶低通 + 死区把单脉冲噪声挡在速度环之外。
 * 若车仍颤可把 ALPHA 调小（如 0.1）或 DEADBAND 调大（如 0.05）；
 * 若觉得低速响应变慢可把 ALPHA 调大（如 0.35）或 DEADBAND 调小。 */
#define SPEED_FEEDBACK_LPF_ALPHA   0.2f
#define CURRENT_SPEED_DEADBAND     0.03f

/* 时间保护最大间隔 */
#define MAX_DT 0.05f

#define MAX_INTEGRAL 100.0f

/* ================================================================
 * ★ 安全限幅宏（顶部统一调参）
 * ================================================================ */
#define MAX_PITCH_SP_RATE   120.0f   /* 期望俯仰角变化率上限 (°/s)，50Hz 下每拍最多 2.4° */
#define MAX_PITCH_OUT       60.0f    /* 姿态内环输出限幅 (%)，原 100 → 60，防止满力翻滚 */
#define MAX_DIFF_OUT        40.0f    /* 转向差速限幅 (%)，原 100 → 40，防止原地打转 */
#define DEFAULT_MAX_PITCH   18.0f    /* 俯仰角限幅默认值(°)，后面会被attitude_set_max_pitch修改，修改car_control.c顶部的即可 */

/* ================================================================
 * ★ 翻滚保护：角速度大 + 输出高 → 立即停机
 * ================================================================ */
#define FLIP_GYRO_THRESHOLD_DPS    250.0f   /* 角速度幅值阈值 (°/s) */
#define FLIP_OUTPUT_THRESHOLD_PCT  30.0f    /* 输出幅值阈值 (%)，两者同时满足才触发 */
#define FLIP_LATCH_MS              500      /* 触发后强制停机 500ms */

// 最大期望俯仰角（度）
static float max_pitch_cmd = DEFAULT_MAX_PITCH;

static float roll_angle  = 0.0f;
static float pitch_angle = 0.0f;
static float pitch_rate  = 0.0f;   // 俯仰角速度 (°/s)
static float current_yaw_rate = 0.0f;

static uint32_t last_time_ms = 0;

static float roll_offset  = 0.0f;
static float pitch_offset = 0.0f;

/* 速度反馈一阶低通的状态（每拍更新），stop 时由 attitude_clean_pid() 清零 */
static float current_linear_filt = 0.0f;

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float prev_setpoint;   // 上一次目标值，用于检测目标过零 / 换向
} PID_t;

static PID_t pid_pitch    = {PITCH_P_DEFAULT,    0.0f,              PITCH_D_DEFAULT,  0.0f, 0.0f, 0.0f};
static PID_t pid_speed    = {SPEED_KP_DEFAULT,   SPEED_KI_DEFAULT,  0.0f,             0.0f, 0.0f, 0.0f};
static PID_t pid_yaw_rate = {YAW_RATE_KP_DEFAULT, 0.0f,             0.0f,             0.0f, 0.0f, 0.0f};

static void pid_init(PID_t *pid, float kp, float ki, float kd) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_setpoint = 0.0f;
}

/**
 * @brief PID 更新
 *  - 目标为 0 时自动清积分
 *  - 目标符号与上次相反（正负切换）时自动清积分
 *  - 清积分时同步重置 prev_error，避免 D 项冲击
 */
static float pid_update(PID_t *pid, float setpoint, float measurement, float dt, bool force_reset) {
    float error = setpoint - measurement;

    bool reset = force_reset ||
                 fabsf(setpoint) < 1e-3f ||
                 (pid->prev_setpoint * setpoint < 0.0f);

    if (reset) {
        pid->integral = 0.0f;
        pid->prev_error = error;
        pid->prev_setpoint = setpoint;
        return pid->kp * error;
    }

    pid->integral += error * dt;

    if (pid->integral > MAX_INTEGRAL) pid->integral = MAX_INTEGRAL;
    if (pid->integral < -MAX_INTEGRAL) pid->integral = -MAX_INTEGRAL;

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    pid->prev_setpoint = setpoint;

    return pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
}

// 从加速度计计算俯仰和滚转（用于互补滤波）
static void accel_to_angles(float ax, float ay, float az, float *roll_acc, float *pitch_acc) {
    *roll_acc  = atan2f(ay, az) * 180.0f / M_PI;
    *pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
}

// 姿态更新（互补滤波），同时计算俯仰角速度
static void attitude_update(void) {
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    float dt = (now_ms - last_time_ms) / 1000.0f;
    if (dt <= 0.0f || dt > 0.05f) {
        last_time_ms = now_ms;
        return;
    }
    last_time_ms = now_ms;

    float ax, ay, az, gx, gy, gz;
    mpu6050_read_all(&ax, &ay, &az, &gx, &gy, &gz);

    current_yaw_rate = gz;

    float roll_acc, pitch_acc;
    accel_to_angles(ax, ay, az, &roll_acc, &pitch_acc);

    float gyro_roll_new  = roll_angle  + gx * dt;
    float gyro_pitch_new = pitch_angle + gy * dt;

    roll_angle  = FILTER_ALPHA * gyro_roll_new  + (1.0f - FILTER_ALPHA) * roll_acc;
    pitch_angle = FILTER_ALPHA * gyro_pitch_new + (1.0f - FILTER_ALPHA) * pitch_acc;

    pitch_rate = gy;
}

void calibrate_zero_offset(void) {
#define ZERO_CALIB_STABLE_THRESHOLD 0.5f
#define ZERO_CALIB_SAMPLE_COUNT   50
#define ZERO_CALIB_SAMPLE_INTERVAL_MS 20

    static float last_roll = 0.0f, last_pitch = 0.0f;
    static int stable_count = 0;
    attitude_update();
    if (fabsf(last_roll - roll_angle) > ZERO_CALIB_STABLE_THRESHOLD ||
        fabsf(last_pitch - pitch_angle) > ZERO_CALIB_STABLE_THRESHOLD) {
        last_roll = roll_angle;
        last_pitch = pitch_angle;
        stable_count = 0;
    } else {
        stable_count++;
        if (stable_count >= ZERO_CALIB_SAMPLE_COUNT) {
            attitude_set_zero_offset(roll_angle, pitch_angle);
            stable_count = 0;
        }
    }
}

void attitude_set_zero_offset(float roll_off, float pitch_off) {
    roll_offset = roll_off;
    pitch_offset = pitch_off;
    if (isnan(roll_angle) || isnan(pitch_angle)) {
        ESP_LOGE(TAG, "Zero offset set: roll or pitch is NaN!");
        led_blink(&board_led_handle, 255, 0, 255, 200, 200, 5);
    } else {
        ESP_LOGI(TAG, "Zero offset set: roll=%.2f, pitch=%.2f", roll_offset, pitch_offset);
    }
}

void attitude_init(void) {
    mpu6050_calibrate_gyro();
    vTaskDelay(pdMS_TO_TICKS(50));
    float ax, ay, az, gx, gy, gz;
    mpu6050_read_all(&ax, &ay, &az, &gx, &gy, &gz);
    accel_to_angles(ax, ay, az, &roll_angle, &pitch_angle);

    /* ★ 开机把当前姿态设为零点，避免 offset 未校准导致速度环持续输出 */
    attitude_set_zero_offset(roll_angle, pitch_angle);

    last_time_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
}

void attitude_get_yaw_rate(float *yaw_rate) {
    *yaw_rate = current_yaw_rate;
}

// 核心级联控制函数
void attitude_stabilize_with_speed(float target_linear_speed,   /* m/s */
                                   float target_angular_rate,   /* °/s */
                                   float current_left_speed,    /* m/s */
                                   float current_right_speed,   /* m/s */
                                   float *left_out, float *right_out) {
    /* 1. 更新姿态 */
    attitude_update();
    float offset_roll  = roll_angle  - roll_offset;
    float offset_pitch = pitch_angle - pitch_offset;
    if (!isfinite(offset_roll) || !isfinite(offset_pitch)) {
        offset_roll  = 0.0f;
        offset_pitch = 0.0f;
        roll_offset  = 0.0f;
        pitch_offset = 0.0f;
        ESP_LOGE(TAG, "Attitude NaN detected! Resetting offsets.");
        led_blink(&board_led_handle, 255, 0, 255, 200, 200, 5);
        return;
    }

    /* 2. 当前线速度：左右轮 m/s 平均值；先低通，再对微小速度做死区，
     *    避免 20ms 窗口的编码器量化噪声被速度环放大成轮子高频颤动 */
    float current_linear = (current_left_speed + current_right_speed) * 0.5f;
    current_linear_filt += SPEED_FEEDBACK_LPF_ALPHA * (current_linear - current_linear_filt);
    current_linear = (fabsf(current_linear_filt) < CURRENT_SPEED_DEADBAND) ? 0.0f : current_linear_filt;

    /* 3. 时间步长 */
    static uint32_t last_control_ms = 0;
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    float dt = (now_ms - last_control_ms) / 1000.0f;
    if (dt <= 0.0f || dt > MAX_DT) dt = 0.02f;
    last_control_ms = now_ms;

    /* ========== 4. 速度外环（PI）→ 期望俯仰角 ========== */
    bool reset_speed_integral = (fabsf(target_linear_speed) < SPEED_ZERO_THRESHOLD);
    float pitch_raw = pid_update(&pid_speed, target_linear_speed, current_linear,
                                 dt, reset_speed_integral);

    /* 期望俯仰角限幅 + 反算抗积分饱和 */
    float pitch_setpoint = pitch_raw;
    if (pitch_setpoint > max_pitch_cmd) {
        pitch_setpoint = max_pitch_cmd;
        if (fabsf(pid_speed.ki) > 1e-6f) {
            pid_speed.integral -= (pitch_raw - pitch_setpoint) / pid_speed.ki;
        }
    } else if (pitch_setpoint < -max_pitch_cmd) {
        pitch_setpoint = -max_pitch_cmd;
        if (fabsf(pid_speed.ki) > 1e-6f) {
            pid_speed.integral -= (pitch_raw - pitch_setpoint) / pid_speed.ki;
        }
    }

    /* ★ 5. 期望俯仰角变化率限幅（防阶跃） */
    {
        static float s_last_pitch_sp = 0.0f;
        float max_delta_sp = MAX_PITCH_SP_RATE * dt;
        if (pitch_setpoint - s_last_pitch_sp >  max_delta_sp)
            pitch_setpoint = s_last_pitch_sp + max_delta_sp;
        else if (s_last_pitch_sp - pitch_setpoint >  max_delta_sp)
            pitch_setpoint = s_last_pitch_sp - max_delta_sp;
        s_last_pitch_sp = pitch_setpoint;
    }

    /* ========== 6. 转向外环（P）→ 期望差速 ========== */
    bool reset_yaw_integral = (fabsf(target_angular_rate) < 1.0f);
    float diff_raw = pid_update(&pid_yaw_rate, target_angular_rate, current_yaw_rate,
                                dt, reset_yaw_integral);

    /* ★ 差速限幅：MAX_DIFF_OUT (40%) 替代原 100% */
    float diff_setpoint = diff_raw;
    if (diff_setpoint > MAX_DIFF_OUT) {
        diff_setpoint = MAX_DIFF_OUT;
        if (fabsf(pid_yaw_rate.ki) > 1e-6f) {
            pid_yaw_rate.integral -= (diff_raw - diff_setpoint) / pid_yaw_rate.ki;
        }
    } else if (diff_setpoint < -MAX_DIFF_OUT) {
        diff_setpoint = -MAX_DIFF_OUT;
        if (fabsf(pid_yaw_rate.ki) > 1e-6f) {
            pid_yaw_rate.integral -= (diff_raw - diff_setpoint) / pid_yaw_rate.ki;
        }
    }

    /* ========== 7. 姿态内环（PD）→ 同向力矩 ========== */
    float pitch_error = pitch_setpoint - offset_pitch;
    float pitch_corr  = pid_pitch.kp * pitch_error - pid_pitch.kd * pitch_rate;

    /* ★ 内环输出限幅：MAX_PITCH_OUT (60%) 替代原 100% */
    if (pitch_corr >  MAX_PITCH_OUT) pitch_corr =  MAX_PITCH_OUT;
    if (pitch_corr < -MAX_PITCH_OUT) pitch_corr = -MAX_PITCH_OUT;

    /* ========== 8. 混控 ========== */
    float left  = pitch_corr - diff_setpoint;
    float right = pitch_corr + diff_setpoint;

    /* 安全保护（原有） */
    if (fabsf(offset_roll) > 40.0f) {
        left  = 0.0f;
        right = 0.0f;
    }

    /* ★ 翻滚检测：pitch/yaw 角速度幅值 + 输出幅值同时超阈值 → 立即停机 */
    {
        static bool     s_flip_latched  = false;
        static uint32_t s_flip_start_ms = 0;
        uint32_t now_flip = xTaskGetTickCount() * portTICK_PERIOD_MS;

        float gyro_mag = sqrtf(pitch_rate * pitch_rate
                             + current_yaw_rate * current_yaw_rate);
        float out_mag  = fmaxf(fabsf(left), fabsf(right));

        if (!s_flip_latched) {
            if (gyro_mag > FLIP_GYRO_THRESHOLD_DPS &&
                out_mag  > FLIP_OUTPUT_THRESHOLD_PCT) {
                ESP_LOGE(TAG, "FLIP detected! gyro=%.1f °/s, out=%.1f%% → STOP",
                         gyro_mag, out_mag);
                s_flip_latched  = true;
                s_flip_start_ms = now_flip;
                left  = 0.0f;
                right = 0.0f;
                pid_speed.integral    = 0.0f;   /* 清积分防恢复冲击 */
                pid_yaw_rate.integral = 0.0f;
            }
        } else {
            left  = 0.0f;
            right = 0.0f;
            if (now_flip - s_flip_start_ms > FLIP_LATCH_MS) {
                s_flip_latched = false;
                ESP_LOGI(TAG, "Flip latch expired, resuming");
            }
        }
    }

    *left_out  = fmaxf(-100.0f, fminf(100.0f, left));
    *right_out = fmaxf(-100.0f, fminf(100.0f, right));

    ESP_LOGI(TAG, "speed_integral: %.2f, speed_set: %.2f, Leftspeed: %.2f, RightSpeed: %.2f,pitch_setpoint:%.2f,pitch_angle:%.2f",
             pid_speed.integral, target_linear_speed, current_left_speed, current_right_speed,
             pitch_setpoint, offset_pitch);
}

// ========== 参数设置接口 ==========
void attitude_set_pid(float flag, float kp, float ki, float kd) {
    if (flag == 1) {
        pid_speed.kp = kp;
        pid_speed.ki = ki;
        pid_speed.kd = kd;
        ESP_LOGI(TAG, "Speed PID: KP=%.2f, KI=%.2f, KD=%.2f", kp, ki, kd);
    } else if (flag == 2) {
        pid_pitch.kp = kp;
        pid_pitch.ki = ki;
        pid_pitch.kd = kd;
        ESP_LOGI(TAG, "Pitch PID: KP=%.2f, KI=%.2f, KD=%.2f", kp, ki, kd);
    } else if (flag == 3) {
        pid_yaw_rate.kp = kp;
        pid_yaw_rate.ki = ki;
        pid_yaw_rate.kd = kd;
        ESP_LOGI(TAG, "Yaw rate PID: KP=%.2f, KI=%.2f, KD=%.2f", kp, ki, kd);
    }
}

void attitude_set_max_pitch(float max_pitch_deg) {
    if (max_pitch_deg > 0 && max_pitch_deg <= 90.0f) {
        max_pitch_cmd = max_pitch_deg;
        ESP_LOGI(TAG, "Max pitch set to %.1f deg", max_pitch_cmd);
    }
}

void attitude_clean_pid(void) {
    current_linear_filt = 0.0f;
    pid_pitch.integral = 0.0f;
    pid_pitch.prev_error = 0.0f;
    pid_pitch.prev_setpoint = 0.0f;

    pid_speed.integral = 0.0f;
    pid_speed.prev_error = 0.0f;
    pid_speed.prev_setpoint = 0.0f;

    pid_yaw_rate.integral = 0.0f;
    pid_yaw_rate.prev_error = 0.0f;
    pid_yaw_rate.prev_setpoint = 0.0f;
}
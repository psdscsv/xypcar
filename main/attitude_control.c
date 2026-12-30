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
#define SPEED_KP_DEFAULT 14.0f
#define SPEED_KI_DEFAULT 6.0f

// 偏航角速度外环 P 默认参数
#define YAW_RATE_KP_DEFAULT 0.25f


/* 速度积分清零阈值（m/s）：目标速度小于 2% 满量程时清积分 */
#define SPEED_ZERO_THRESHOLD 0.02f

/* C：制动/减速时的速度误差限幅 (m/s)。
 * 只限制“误差方向与当前速度相反”的减速阶段，避免松开或反打时
 * 产生过大的反向倾角；正常加速（含从 0 起步）不限制误差，保持响应。 */
#define SPEED_ERROR_LIMIT_MS       1.0f

/* B：反向两段控制。目标速度方向与实测速度方向相反、且仍在较快滑行时，
 * 期望倾角只允许到刹车上限；实测速度降到阈值以下后才放开正常反向加速。 */
#define REVERSE_BRAKE_PITCH_DEG    15.0f
#define REVERSE_STOP_SPEED_MS      0.10f

/* 时间保护最大间隔 */
#define MAX_DT 0.05f

#define MAX_INTEGRAL 100.0f

/* ================================================================
 * 新电机驱动增益补偿
 * 新 PCB 每路电机单独一片驱动，扭矩/电流输出能力比旧的双路驱动更强，
 * 相当于被控对象增益变大。原 PID 增益在大倾角（如 30°）回正时会
 * 过冲、震荡，最后失稳。这里统一把最终控制输出乘以系数，
 * 等效于同时缩小速度环/姿态环/转向环的增益，让闭环增益回到旧驱动水平。
 * 默认 0.5；可通过 attitude_set_pid(flag=4, kp, ...) 在线修改。
 * ================================================================ */
static float s_control_output_scale = 0.5f;   /* flag=4 的 kp */

/* ================================================================
 * 大倾角保护：本车重心在下（不倒翁），倾角超过 FALL_TILT_DEG 时停掉轮子输出，
 * 让重力把车身摆回，避免大倾角时轮子乱转或主动回正与重力打架。
 * 回到恢复角度内并稳定若干拍后自动恢复控制。
 * 恢复角度、稳定拍数可通过 attitude_set_pid(flag=4, ki, kd) 在线修改。
 * ================================================================ */
#define FALL_TILT_DEG            60.0f
static float s_recover_tilt_deg     = 15.0f;  /* flag=4 的 ki */
static int   s_recover_stable_ticks = 25;     /* flag=4 的 kd，25 × 20ms = 0.5s */

// 最大期望俯仰角（度）
static float max_pitch_cmd = 45.0f;

static float roll_angle = 0.0f;
static float pitch_angle = 0.0f;
static float pitch_rate = 0.0f;   // 俯仰角速度 (°/s)
static float current_yaw_rate = 0.0f;

static uint32_t last_time_ms = 0;

static float roll_offset = 0.0f;
static float pitch_offset = 0.0f;

/* 跌倒保护状态 */
static bool  s_fall_stopped = false;
static int   s_upright_ticks = 0;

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
 *
 * 关键改动：
 *  - 目标为 0 时自动清积分
 *  - 目标符号与上次相反（正负切换）时自动清积分
 *  - 清积分时同步重置 prev_error，避免 D 项冲击
 *  - force_reset 供外部显式强制清积分
 */
static float pid_update(PID_t *pid, float setpoint, float measurement, float dt, bool force_reset,
                        float max_abs_error) {
    float error = setpoint - measurement;
    if (max_abs_error > 0.0f) {
        if (error > max_abs_error) error = max_abs_error;
        else if (error < -max_abs_error) error = -max_abs_error;
    }

    // 判断是否需要清积分
    bool reset = force_reset ||
                 fabsf(setpoint) < 1e-3f ||
                 (pid->prev_setpoint * setpoint < 0.0f);

    if (reset) {
        pid->integral = 0.0f;
        pid->prev_error = error;         // 防止换向瞬间 D 项冲击
        pid->prev_setpoint = setpoint;
        return pid->kp * error;          // 本次只输出比例项
    }

    pid->integral += error * dt;

    // 积分限幅（保守值，防止饱和）
    if (pid->integral > MAX_INTEGRAL) pid->integral = MAX_INTEGRAL;
    if (pid->integral < -MAX_INTEGRAL) pid->integral = -MAX_INTEGRAL;

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    pid->prev_setpoint = setpoint;

    return pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
}

// 从加速度计计算俯仰和滚转（用于互补滤波）
static void accel_to_angles(float ax, float ay, float az, float *roll_acc, float *pitch_acc) {
    *roll_acc = atan2f(ay, az) * 180.0f / M_PI;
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

    // 保存偏航角速度（已校准）
    current_yaw_rate = gz;

    // 加速度计角度
    float roll_acc, pitch_acc;
    accel_to_angles(ax, ay, az, &roll_acc, &pitch_acc);

    // 陀螺仪积分
    float gyro_roll_new  = roll_angle + gx * dt;
    float gyro_pitch_new = pitch_angle + gy * dt;

    // 互补滤波
    roll_angle  = FILTER_ALPHA * gyro_roll_new  + (1.0f - FILTER_ALPHA) * roll_acc;
    pitch_angle = FILTER_ALPHA * gyro_pitch_new + (1.0f - FILTER_ALPHA) * pitch_acc;

    // 俯仰角速度直接使用陀螺仪 Y 轴（零偏已在 MPU6050 校准中处理）
    pitch_rate = gy;
if(now_ms % 1000 < 20) { // 每秒打印一次
    ESP_LOGI(TAG, "Roll: %.2f, Pitch: %.2f, PitchRate: %.2f, YawRate: %.2f",
             roll_angle, pitch_angle, pitch_rate, current_yaw_rate);
    
}
}
void calibrate_zero_offset(void) {
// 零位校准相关
#define ZERO_CALIB_STABLE_THRESHOLD 0.5f   // 角度变化小于0.5度认为稳定
#define ZERO_CALIB_SAMPLE_COUNT   50       // 需要连续稳定多少次
#define ZERO_CALIB_SAMPLE_INTERVAL_MS 20   // 每次采样间隔(ms)

    static float last_roll = 0.0f, last_pitch = 0.0f;
    static int stable_count = 0;
    attitude_update();
    if (fabsf(last_roll - roll_angle) > ZERO_CALIB_STABLE_THRESHOLD ||
        fabsf(last_pitch - pitch_angle) > ZERO_CALIB_STABLE_THRESHOLD) {
        last_roll = roll_angle;
        last_pitch = pitch_angle;
        stable_count = 0; // 不稳定，重置计数
    } else {
        stable_count++;
        if (stable_count >= ZERO_CALIB_SAMPLE_COUNT) {
            // 稳定足够次数，进行校准
            attitude_set_zero_offset(roll_angle, pitch_angle);
            stable_count = 0; // 重置计数，等待下次校准
        }
    }
}

void attitude_set_zero_offset(float roll_off, float pitch_off) {
    roll_offset = roll_off;
    pitch_offset = pitch_off;
    // 检查 NaN
    if (isnan(roll_angle) || isnan(pitch_angle)) {
        ESP_LOGE(TAG, "Zero offset set: roll or pitch is NaN!");
        led_blink(&board_led_handle, 255, 0, 255, 200, 200, 5);
    } else {
        //ESP_LOGI(TAG, "Zero offset set: roll=%.2f, pitch=%.2f", roll_offset, pitch_offset);禁用
    }
}

void attitude_init(void) {
    mpu6050_calibrate_gyro();
    vTaskDelay(pdMS_TO_TICKS(50));
    float ax, ay, az, gx, gy, gz;
    mpu6050_read_all(&ax, &ay, &az, &gx, &gy, &gz);
    accel_to_angles(ax, ay, az, &roll_angle, &pitch_angle);
    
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
        offset_roll = 0.0f;
        offset_pitch = 0.0f;
        roll_offset = 0.0f;
        pitch_offset = 0.0f;
        ESP_LOGE(TAG, "Attitude NaN detected! Resetting offsets.");
    led_blink(&board_led_handle, 255, 0, 255, 200, 200, 5); // 红色闪烁表示错误
    return;
    }

    /* 大倾角保护：停输出让重心在下的车身靠重力回摆，避免轮子狂转 */
    float tilt_abs = fmaxf(fabsf(offset_pitch), fabsf(offset_roll));
    if (s_fall_stopped) {
        if (tilt_abs < s_recover_tilt_deg) {
            if (++s_upright_ticks >= s_recover_stable_ticks) {
                s_fall_stopped = false;
                s_upright_ticks = 0;
                ESP_LOGI(TAG, "Upright again, resume control (tilt<%.1f, ticks=%d)",
                         s_recover_tilt_deg, s_recover_stable_ticks);
            }
        } else {
            s_upright_ticks = 0;
        }
        *left_out = 0.0f;
        *right_out = 0.0f;
        return;
    }
    if (tilt_abs > FALL_TILT_DEG) {
        attitude_clean_pid();
        s_fall_stopped = true;
        s_upright_ticks = 0;
        *left_out = 0.0f;
        *right_out = 0.0f;
        ESP_LOGW(TAG, "Tilt %.1f deg (pitch %.1f, roll %.1f): fall stop",
                 tilt_abs, offset_pitch, offset_roll);
        return;
    }

    /* 2. 当前线速度：直接取左右轮 m/s 平均值，不再归一化 */
    float current_linear = (current_left_speed + current_right_speed) * 0.5f;

    /* 3. 时间步长 */
    static uint32_t last_control_ms = 0;
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    float dt = (now_ms - last_control_ms) / 1000.0f;
    if (dt <= 0.0f || dt > MAX_DT) dt = 0.02f;
    last_control_ms = now_ms;

    /* ========== 4. 速度外环（PI）→ 期望俯仰角 ==========
     * setpoint / measurement 单位都是 m/s，误差也是 m/s
     * 输出是 kp·e + ki·∫e  → 单位：度 */
    bool reset_speed_integral = (fabsf(target_linear_speed) < SPEED_ZERO_THRESHOLD);
    /* C：只在减速/制动时限制速度误差幅值；正常加速不限制，避免起步发肉 */
    float speed_error = target_linear_speed - current_linear;
    bool braking = (speed_error * current_linear < 0.0f);
    float error_limit = braking ? SPEED_ERROR_LIMIT_MS : 0.0f;
    float pitch_raw = pid_update(&pid_speed, target_linear_speed, current_linear,
                                 dt, reset_speed_integral, error_limit);

    /* B：目标与实测速度方向相反且还在明显滑行时，只允许到刹车倾角 */
    float pitch_limit = max_pitch_cmd;
    bool reversing = (target_linear_speed * current_linear < 0.0f) &&
                     (fabsf(current_linear) > REVERSE_STOP_SPEED_MS);
    if (reversing && REVERSE_BRAKE_PITCH_DEG < pitch_limit) {
        pitch_limit = REVERSE_BRAKE_PITCH_DEG;
    }

    /* 期望俯仰角限幅 + 反算抗积分饱和 */
    float pitch_setpoint = pitch_raw;
    if (pitch_setpoint > pitch_limit) {
        pitch_setpoint = pitch_limit;
        if (fabsf(pid_speed.ki) > 1e-6f) {
            pid_speed.integral -= (pitch_raw - pitch_setpoint) / pid_speed.ki;
        }
    } else if (pitch_setpoint < -pitch_limit) {
        pitch_setpoint = -pitch_limit;
        if (fabsf(pid_speed.ki) > 1e-6f) {
            pid_speed.integral -= (pitch_raw - pitch_setpoint) / pid_speed.ki;
        }
    }

    /* ========== 5. 转向外环（P）→ 期望差速（%/°/s 语义） ========== */
    bool reset_yaw_integral = (fabsf(target_angular_rate) < 1.0f); /* °/s */
    float diff_raw = pid_update(&pid_yaw_rate, target_angular_rate, current_yaw_rate,
                                dt, reset_yaw_integral, 0.0f);

    float diff_setpoint = diff_raw;
    if (diff_setpoint > 100.0f) {
        diff_setpoint = 100.0f;
        if (fabsf(pid_yaw_rate.ki) > 1e-6f) {
            pid_yaw_rate.integral -= (diff_raw - diff_setpoint) / pid_yaw_rate.ki;
        }
    } else if (diff_setpoint < -100.0f) {
        diff_setpoint = -100.0f;
        if (fabsf(pid_yaw_rate.ki) > 1e-6f) {
            pid_yaw_rate.integral -= (diff_raw - diff_setpoint) / pid_yaw_rate.ki;
        }
    }

    /* ========== 6. 姿态内环（PD）→ 同向力矩 ========== */
    float pitch_error = pitch_setpoint - offset_pitch;
    float pitch_corr  = pid_pitch.kp * pitch_error - pid_pitch.kd * pitch_rate;

    const float MAX_PITCH_OUT = 100.0f;
    if (pitch_corr >  MAX_PITCH_OUT) pitch_corr =  MAX_PITCH_OUT;
    if (pitch_corr < -MAX_PITCH_OUT) pitch_corr = -MAX_PITCH_OUT;

    /* ========== 7. 混控 ========== */
    float left  = pitch_corr - diff_setpoint;
    float right = pitch_corr + diff_setpoint;

    /* 安全保护 */
    if (fabsf(offset_pitch) > 40.0f) {
        /* 可选：降低输出 */
    }
    if (fabsf(offset_roll) > 40.0f) {
        left  = 0.0f;
        right = 0.0f;
    }

    /* 新驱动输出能力更强，按比例缩小控制输出，等效降低各环增益 */
    left  *= s_control_output_scale;
    right *= s_control_output_scale;

    *left_out  = fmaxf(-100.0f, fminf(100.0f, left));
    *right_out = fmaxf(-100.0f, fminf(100.0f, right));
    ESP_LOGI(TAG,"left_speed:%.2f,right_speed:%.2f",current_left_speed,current_right_speed);
/*
    ESP_LOGI(TAG, "speed_integral: %.2f, speed_set: %.2f, Leftspeed: %.2f, RightSpeed: %.2f,pitch_setpoint:%.2f,pitch_angle:%.2f",
             pid_speed.integral, target_linear_speed, current_left_speed, current_right_speed, pitch_setpoint, offset_pitch);
*/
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
    } else if (flag == 4) {
        /* flag=4: kp=输出总缩放, ki=恢复角度阈值(°), kd=恢复稳定拍数(每拍20ms) */
        if (kp > 0.0f) {
            s_control_output_scale = kp;
        }
        if (ki > 0.0f && ki < FALL_TILT_DEG) {
            s_recover_tilt_deg = ki;
        }
        if (kd >= 1.0f) {
            s_recover_stable_ticks = (int)(kd + 0.5f);
        }
        ESP_LOGI(TAG, "Recovery params: scale=%.2f, recover_tilt=%.1f, ticks=%d",
                 s_control_output_scale, s_recover_tilt_deg, s_recover_stable_ticks);
    }
}

void attitude_set_max_pitch(float max_pitch_deg) {
    if (max_pitch_deg > 0 && max_pitch_deg <= 90.0f) {
        max_pitch_cmd = max_pitch_deg;
        ESP_LOGI(TAG, "Max pitch set to %.1f deg", max_pitch_cmd);
    }
}

void attitude_clean_pid(void) {
    s_fall_stopped = false;
    s_upright_ticks = 0;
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
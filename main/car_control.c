// car_control.c
#include "car_control.h"
#include "motor_control.h"
#include "encoder.h"
#include "attitude_control.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>
#include <math.h>
#include "mpu6050.h"

static const char *TAG = "CarCtrl";

/* ================================================================
 * 控制周期与速度规划宏（顶部统一调参）
 * ================================================================ */
#define CONTROL_PERIOD_MS       20       /* 控制周期：50Hz */
#define MAX_ACCEL_MS2           12.0f    /* 正常加速度限制 (m/s²)，原 10，配合更高速度环增益 */
#define BRAKE_ACCEL_MS2         25.0f    /* 换向刹车减速度 (m/s²)，应 > MAX_ACCEL_MS2 */
#define REVERSE_MIN_SPEED_MS    0.3f     /* 车速低于此值才允许换向加速 */
#define MAX_PITCH_CMD_DEG       30.0f    /* 期望俯仰角限幅（°），平衡车 15~20° 足够 */

/* ================================================================ */
float speed = 0.0f;          /* m/s */
float turn_rate = 0.0f;     /* °/s */

static car_control_params_t s_params = {
    .stop           = 1,
    .target_speed   = 0.0f,          /* m/s */
    .target_turn    = 0.0f,          /* °/s */
    .pid_flag       = 0.0f,
    .pid_kp         = 0.0f,
    .pid_ki         = 0.0f,
    .pid_kd         = 0.0f,
};

static SemaphoreHandle_t s_params_mutex = NULL;

static void control_task(void *pvParameters) {
    car_control_params_t params;
    float left_spd, right_spd;              /* m/s */
    float target_linear_spd;                /* m/s */
    float target_angular_rate_dps;          /* °/s */
    float left_out, right_out;

    /* ★ 速度规划状态（函数内 static，仅 control_task 使用） */
    static float s_ramped_speed = 0.0f;     /* 斜率限制后的实际目标速度 */
    static float s_last_target  = 0.0f;     /* 上一拍的目标速度，用于换向检测 */

    const float DT_CTRL = CONTROL_PERIOD_MS / 1000.0f;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        car_control_get_params(&params);

        if (params.stop) {
            motor_set_speed(0, 0);
            attitude_clean_pid();
            calibrate_zero_offset();
            /* ★ 停车清零规划状态 */
            s_ramped_speed = 0.0f;
            s_last_target  = 0.0f;
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
            continue;
        }

        /* 获取当前轮速（m/s） */
        encoder_get_speed(&left_spd, &right_spd);
speed = (left_spd + right_spd) / 2.0f;
turn_rate = (right_spd - left_spd) / (2.0f * WHEEL_RADIUS) * (180.0f / M_PI);  /* °/s */
        /* ============================================================
         * ★ 速度规划：换向刹车 + 正常斜率限制
         * ============================================================ */
        bool reversing = (s_last_target * params.target_speed < 0.0f);

        if (reversing && fabsf(s_ramped_speed) > REVERSE_MIN_SPEED_MS) {
            /* 目标符号翻转且车还在原方向跑：先以 BRAKE_ACCEL_MS2 刹到 0 */
            float brake_step = BRAKE_ACCEL_MS2 * DT_CTRL;
            if (s_ramped_speed > 0.0f)
                s_ramped_speed = fmaxf(0.0f, s_ramped_speed - brake_step);
            else
                s_ramped_speed = fminf(0.0f, s_ramped_speed + brake_step);
            /* 本拍不跟新目标，继续刹车 */
        } else {
            /* 正常斜率限制：每拍最多变化 MAX_ACCEL_MS2 × DT */
            float diff = params.target_speed - s_ramped_speed;
            float max_step = MAX_ACCEL_MS2 * DT_CTRL;
            if (diff >  max_step) diff =  max_step;
            if (diff < -max_step) diff = -max_step;
            s_ramped_speed += diff;
        }

        target_linear_spd       = s_ramped_speed;
        target_angular_rate_dps = params.target_turn;

        /* 级联控制：速度环(PI) + 姿态内环(PD) + 转向环(P) */
        attitude_stabilize_with_speed(target_linear_spd, target_angular_rate_dps,
                                      left_spd, right_spd,
                                      &left_out, &right_out);

        motor_set_speed(left_out, right_out);

        /* 更新换向检测基准 */
        s_last_target = params.target_speed;

        ESP_LOGD(TAG,
                 "tgt: v=%.2f(ramp=%.2f) m/s, w=%.2f °/s | meas: L=%.2f R=%.2f | out: L=%.2f R=%.2f",
                 params.target_speed, s_ramped_speed, target_angular_rate_dps,
                 left_spd, right_spd, left_out, right_out);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

void car_control_init(void) {
    s_params_mutex = xSemaphoreCreateMutex();
    if (s_params_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return;
    }

    /* 把默认速度环 PI 同步给姿态控制器（flag=1 表示速度环） */
    attitude_set_pid(s_params.pid_flag,
                     s_params.pid_kp,
                     s_params.pid_ki,
                     s_params.pid_kd);
    /* ★ 期望俯仰角限幅：从 45° 降到 18° */
    attitude_set_max_pitch(MAX_PITCH_CMD_DEG);

    xTaskCreate(control_task, "car_ctrl", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Car control initialized. Speed unit: m/s, max_accel=%.2f m/s^2, max_pitch=%.1f deg",
             MAX_ACCEL_MS2, MAX_PITCH_CMD_DEG);
}

void car_control_update_params(const car_control_params_t *params) {
    if (params == NULL || s_params_mutex == NULL) return;

    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    s_params = *params;
    xSemaphoreGive(s_params_mutex);

    /* 更新 PID */
    attitude_set_pid(s_params.pid_flag,
                     params->pid_kp,
                     params->pid_ki,
                     params->pid_kd);

    ESP_LOGD(TAG,
             "Params: v=%.2f m/s, w=%.2f °/s, PID=(%.2f,%.2f,%.2f)",
             params->target_speed, params->target_turn,
             params->pid_kp, params->pid_ki, params->pid_kd);
}

void car_control_get_params(car_control_params_t *params) {
    if (params == NULL) return;
    if (s_params_mutex == NULL) {
        memset(params, 0, sizeof(*params));
        return;
    }
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    *params = s_params;
    xSemaphoreGive(s_params_mutex);
}
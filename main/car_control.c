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

/* 遥测用的实时速度/转向角速度（供 main.c 的 BLE 上报使用） */
float speed = 0.0f;          /* m/s */
float turn_rate = 0.0f;      /* °/s */

static car_control_params_t s_params = {
    .stop           = 1,
    .target_speed   = 0.0f,          /* m/s */
    .target_turn    = 0.0f,          /* °/s */
    .pid_flag      = 0.0f,
    .pid_kp   = 0.0f,
    .pid_ki   = 0.0f,
    .pid_kd   = 0.0f,
};

static SemaphoreHandle_t s_params_mutex = NULL;

#define CONTROL_PERIOD_MS 20   /* 50Hz */
/* BLE/Web 正在持续下发控制时，ESP-NOW 空闲/摇杆包不能覆盖它。
 * 遥控器的急停（stop=1）不受这个优先级影响，并且会锁住 BLE。 */
#define BLE_PRIORITY_WINDOW_MS 300

static volatile bool s_espnow_stop_latched = false;
static bool s_have_ble_update = false;
static uint32_t s_last_ble_update_ms = 0;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void control_task(void *pvParameters) {
    car_control_params_t params;
    float left_spd, right_spd;              /* m/s */
    float target_linear_spd;                /* m/s */
    float target_angular_rate_dps;          /* °/s */
    float left_out, right_out;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        car_control_get_params(&params);

        if (params.stop) {
            motor_set_speed(0, 0);
            attitude_clean_pid();
            calibrate_zero_offset();
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
            continue;
        }

        /* 获取当前轮速（m/s） */
        encoder_get_speed(&left_spd, &right_spd);
        speed=left_spd;
        turn_rate=right_spd;
        /*
        speed = (left_spd + right_spd) / 2.0f;
        turn_rate = (right_spd - left_spd) / (2.0f * WHEEL_RADIUS) * (180.0f / M_PI);  
        */
        /* 目标速度、目标转向角速度都不做变化率限制，直接使用遥控目标 */
        target_linear_spd       = params.target_speed;
        target_angular_rate_dps = params.target_turn;

        /* 级联控制：速度环(PI) + 姿态内环(PD) + 转向环(P) */
        attitude_stabilize_with_speed(target_linear_spd, target_angular_rate_dps,
                                      left_spd, right_spd,
                                      &left_out, &right_out);

        motor_set_speed(left_out, right_out);

        ESP_LOGD(TAG,
                 "tgt: v=%.2f m/s, w=%.2f °/s | meas: L=%.2f R=%.2f | out: L=%.2f R=%.2f",
                 target_linear_spd, target_angular_rate_dps,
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
    attitude_set_max_pitch(45.0f);

    xTaskCreate(control_task, "car_ctrl", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Car control initialized. Speed unit: m/s");
}

void car_control_update_params(const car_control_params_t *params) {
    if (params == NULL || s_params_mutex == NULL) return;

    car_control_params_t local = *params;
    const uint32_t now = now_ms();

    if (local.source == CAR_CTRL_SOURCE_ESPNOW) {
        if (local.stop) {
            /* 遥控急停锁存：即使 BLE 之后继续发包也必须保持停车。 */
            s_espnow_stop_latched = true;
        } else {
            s_espnow_stop_latched = false;
            if (s_have_ble_update &&
                (uint32_t)(now - s_last_ble_update_ms) < BLE_PRIORITY_WINDOW_MS) {
                /* 模型导航/BLE 遥控正在控制，忽略 ESP-NOW 摇杆和空闲包。 */
                ESP_LOGD(TAG, "Ignore ESP-NOW motion: BLE control is active");
                return;
            }
        }
    } else if (local.source == CAR_CTRL_SOURCE_ESPNOW_TIMEOUT) {
        /* 遥控掉线保护产生的停车：只停一次，不锁 BLE，允许手机接管。 */
    } else {
        s_have_ble_update = true;
        s_last_ble_update_ms = now;
        if (s_espnow_stop_latched) {
            local.stop = 1;
            local.target_speed = 0.0f;
            local.target_turn = 0.0f;
        }
    }

    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    s_params = local;
    xSemaphoreGive(s_params_mutex);

    /* 更新 PID */
    attitude_set_pid(local.pid_flag,
                     local.pid_kp,
                     local.pid_ki,
                     local.pid_kd);

    ESP_LOGD(TAG,
             "Params: v=%.2f m/s, w=%.2f °/s, PID=(%.2f,%.2f,%.2f)",
             local.target_speed, local.target_turn,
             local.pid_kp, local.pid_ki, local.pid_kd);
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
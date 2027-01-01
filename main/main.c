#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "motor_control.h"
#include "mpu6050.h"
#include "encoder.h"
#include "attitude_control.h"
#include "car_control.h"
#include "wifi_manager.h"
#include "web_control.h"
#include "ble_control.h"
#include "espnow_remote.h"
#include "led_manager.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "MAIN";

// 距离/遥测上报周期：40ms（25Hz）
#define TELEMETRY_PERIOD_MS   40

void app_main(void) {
    // 1. 硬件初始化
    motor_init();
    mpu6050_init();
    encoder_init();
    vTaskDelay(pdMS_TO_TICKS(100));

    // 2. 姿态估计（含陀螺仪零偏校准，约 0.6s，期间保持静止）
    if (!attitude_init()) {
        ESP_LOGE(TAG, "Attitude init failed: check MPU6050 (SDA=GPIO1, SCL=GPIO2)");
    }

    // 3. 行驶控制任务：轮速 PI + 偏航 PI + 悬挂摆阻尼（50Hz）
    car_control_init();

    // 4. WiFi / Web（按需打开）
    nvs_flash_init();
    // wifi_init();
    // web_control_init();

    // 4.5 ESP-NOW 遥控接收（ESP32-C3 摇杆遥控器）
    espnow_remote_init();

    // 5. BLE
    ble_control_init();

    ESP_LOGI(TAG, "System ready.");

    TickType_t last_wake = xTaskGetTickCount();
    float min_voltage = motor_read_supply_voltage();
    if (min_voltage <= 0.0f) min_voltage = 20.0f;

    while (1) {
        // 只有“已连接且已订阅”才发，避免未连接时日志刷屏 + 无谓开销
        if (ble_control_is_connected()) {
            char dist_data[128];
            const float vbat = motor_read_supply_voltage();
            if (vbat > 0.0f && vbat < min_voltage) min_voltage = vbat;

            // 单帧遥测：L/R 轮速、电压、遥控急停锁存、导航计数，
            // 末尾附带 GPS 导航融合定位用的左右轮累计距离。
            // 合并成一帧，避免 25Hz 下每个周期发两次通知占满 BLE，也避免 App 显示交替闪烁。
            float ldist = 0.0f, rdist = 0.0f;
            attitude_get_angles(&ldist, &rdist);
            //encoder_get_distance(&ldist, &rdist);
            int n = snprintf(dist_data, sizeof(dist_data),
                             "L%.1f,R%.1f,%.1fV,RS=%d,NV=%lu,D=%.2f/%.2f",
                             speed, turn_rate, min_voltage,
                             espnow_remote_stop_latched() ? 1 : 0,
                             (unsigned long)espnow_remote_nav_event_count(),
                             ldist, rdist);
            if (n > 0 && n < (int)sizeof(dist_data)) {
                ble_control_send_data((uint8_t *)dist_data, (size_t)n);
            }
        }

        // 固定 40ms 节拍，保证遥测上报频率稳定
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

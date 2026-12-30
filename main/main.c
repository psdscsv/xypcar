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
#include <stdio.h>
#include <string.h>

static const char *TAG = "MAIN";

// 距离上报周期：40ms（25Hz），和原来 encoder.c 里一致
#define TELEMETRY_PERIOD_MS   40
// 电池日志周期：1s
#define BATTERY_LOG_PERIOD_MS 1000

void app_main(void) {
    // 1. 硬件初始化
    motor_init();
    mpu6050_init();
    encoder_init();
    //board_led_init();
    vTaskDelay(pdMS_TO_TICKS(100));

    // 2. 姿态解算（含陀螺仪校准）
    attitude_init();

    // 3. 小车闭环控制任务（速度+姿态）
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

    TickType_t last_wake      = xTaskGetTickCount();
    uint32_t   telemetry_tick = 0;
float min_voltage = 20.0f;

    while (1) {
        /* ---------- 1) 距离上报（25Hz） ---------- */
        if (++telemetry_tick * TELEMETRY_PERIOD_MS >= TELEMETRY_PERIOD_MS) {
            telemetry_tick = 0;

            // 只有"已连接且已订阅"才发，避免未连接时日志刷屏 + 无谓开销
            if (ble_control_is_connected()) {
                char dist_data[80];
                min_voltage=(motor_read_supply_voltage()<min_voltage)?motor_read_supply_voltage():min_voltage;
                int n = snprintf(dist_data, sizeof(dist_data),
                                 "L%.1f,R%.1f,%.1fV,RS=%d,NV=%lu",
                                 speed,turn_rate, min_voltage,
                                 espnow_remote_stop_latched() ? 1 : 0,
                                 (unsigned long)espnow_remote_nav_event_count());
                if (n > 0 && n < (int)sizeof(dist_data)) {
                    ble_control_send_data((uint8_t *)dist_data, (size_t)n);
                }
            }
        }

        /* ---------- 3) 可选 LED 状态 ---------- */
        /*
        if (ble_control_is_connected())
            led_rainbow(&board_led_handle, 1000, 20);
        else
            led_blink(&board_led_handle, 0, 10, 0, 500, 500, 1);
        */

        // 固定 40ms 节拍，保证距离上报频率稳定
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}
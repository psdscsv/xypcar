#ifndef ESPNOW_REMOTE_H
#define ESPNOW_REMOTE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP-NOW 遥控接收（ESP32-C3 摇杆遥控器 -> ESP32-S3 小车）
 * 需在 nvs_flash_init() 之后调用；会启动 WiFi STA 并在固定信道接收。
 */
void espnow_remote_init(void);

/* 最近一次遥控器急停锁存状态。BLE 遥测会把它回传给手机 App。 */
bool espnow_remote_stop_latched(void);

/* 遥控器 BOOT 键每按一次，reserved bit0 产生一个脉冲，这里计数 +1。
 * App 读取该计数并据此启停模型导航（必须保持 25Hz 遥测可读）。 */
uint32_t espnow_remote_nav_event_count(void);

#ifdef __cplusplus
}
#endif

#endif // ESPNOW_REMOTE_H

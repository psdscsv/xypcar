#ifndef ESPNOW_REMOTE_H
#define ESPNOW_REMOTE_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ESP-NOW 遥控接收（ESP32-C3 摇杆遥控器 -> ESP32-S3 小车）
 * 需在 nvs_flash_init() 之后调用；会启动 WiFi STA 并在固定信道接收。
 */
void espnow_remote_init(void);

#ifdef __cplusplus
}
#endif

#endif // ESPNOW_REMOTE_H

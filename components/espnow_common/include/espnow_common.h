#pragma once

#include "esp_err.h"
#include "esp_now.h"
#include <stdint.h>

#define ESPNOW_CHANNEL       1
#define ESPNOW_PMK           "pmk1234567890123"
#define ESPNOW_LMK           "lmk1234567890123"
#define ESPNOW_MAX_DATA_LEN  250

// 消息类型
typedef enum {
    ESPNOW_MSG_TYPE_DATA = 0,
    ESPNOW_MSG_TYPE_ACK  = 1,
} espnow_msg_type_t;

// 消息结构
typedef struct {
    espnow_msg_type_t type;      // 4
    uint32_t seq;                // 4
    uint16_t payload_len;        // 2
    uint8_t  payload[200];       // 200
} __attribute__((packed)) espnow_msg_t;

// 广播地址
extern const uint8_t ESPNOW_BROADCAST_MAC[6];

// 初始化 WiFi + ESP-NOW
esp_err_t espnow_common_init(void);

// 添加对端设备
esp_err_t espnow_add_peer(const uint8_t *mac, bool is_broadcast);

// 发送消息
esp_err_t espnow_send(const uint8_t *mac, const espnow_msg_t *msg);

// 删除对端
esp_err_t espnow_remove_peer(const uint8_t *mac);
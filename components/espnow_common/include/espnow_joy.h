#pragma once

#include <stdint.h>

/*
 * ESP-NOW 摇杆遥控载荷（放在 espnow_msg_t.payload 中发送）
 *
 * 发送端：xypcar_remote（ESP32-C3 遥控器）
 * 接收端：xypcar（ESP32-S3 小车）
 * 两端 main 目录外都有一份 components/espnow_common，此文件必须保持一致。
 */
typedef struct __attribute__((packed)) {
    int16_t throttle;   /* 油门 -100 ~ +100，正 = 前进（推杆向上） */
    int16_t steer;      /* 转向 -100 ~ +100，正 = 右转（推杆向右） */
    uint8_t stop;       /* 1 = 急停锁存，0 = 正常 */
    uint8_t reserved;   /* bit0: 模型导航切换脉冲（遥控器 BOOT 键，高有效，120ms） */
} espnow_joy_cmd_t;

// car_control.h
#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------
 * 统一速度单位：m/s
 * 上层协议（BLE/Web）仍然发送 ±100 的归一化值，
 * 由各自的转换点负责换算为 m/s：
 *     速度(m/s) = 上层值 / 100.0f * CAR_MAX_SPEED_MS
 * ------------------------------------------------------------------ */
extern float speed;
extern float turn_rate;
/* 控制来源：用于 ESP-NOW 遥控掉线保护，避免误停 BLE/Web 正在控制的小车 */
typedef enum {
    CAR_CTRL_SOURCE_OTHER  = 0,  /* BLE / Web 等（默认，不参与遥控看门狗） */
    CAR_CTRL_SOURCE_ESPNOW = 1,  /* ESP32-C3 摇杆遥控器实际数据包 */
    CAR_CTRL_SOURCE_ESPNOW_TIMEOUT = 2, /* 遥控掉线看门狗产生的停车，不锁 BLE */
} car_ctrl_source_t;

typedef struct {
    int   stop;             /* 1: 停止 */
    float target_speed;     /* 目标线速度 (m/s)，范围 ±CAR_MAX_SPEED_MS */
    float target_turn;      /* 目标偏航角速度 (°/s) */

    float pid_kp;
    float pid_ki;
    float pid_kd;

    float pid_flag;        

    uint8_t source;         /* car_ctrl_source_t：最近一次写入参数的控制来源 */
} car_control_params_t;

void car_control_init(void);
void car_control_update_params(const car_control_params_t *params);
void car_control_get_params(car_control_params_t *params);

#ifdef __cplusplus
}
#endif

#endif // CAR_CONTROL_H
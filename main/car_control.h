// car_control.h
#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 遥测用的实时轮速：
 *   speed      = 左轮线速度 (m/s)
 *   turn_rate  = 右轮线速度 (m/s)
 * 变量名沿用旧版（main.c / App 的 L、R 遥测字段依赖它们）。 */
extern float speed;
extern float turn_rate;

/* 控制来源：用于 ESP-NOW 遥控掉线保护，避免误停 BLE/Web 正在控制的小车 */
typedef enum {
    CAR_CTRL_SOURCE_OTHER          = 0,  /* BLE / Web 等（默认，不参与遥控看门狗） */
    CAR_CTRL_SOURCE_ESPNOW         = 1,  /* ESP32-C3 摇杆遥控器实际数据包 */
    CAR_CTRL_SOURCE_ESPNOW_TIMEOUT = 2,  /* 遥控掉线看门狗产生的停车，不锁 BLE */
} car_ctrl_source_t;

typedef struct {
    int   stop;             /* 1: 停止（H 桥 coast） */
    float target_speed;     /* 目标线速度 (m/s)，正 = 前进 */
    float target_turn;      /* 目标偏航角速度 (°/s)，正 = 左转/逆时针（与 IMU +Z 一致）。
                               上层 App/遥控的“右转”输入经 BLE/ESP-NOW 换算后为负值。 */

    /* ---- 以下 PID 字段仅为兼容旧版 BLE 协议保留，新控制器不再采用 ----
     * 旧版这些参数的含义是“倒立摆俯仰环/速度环”的增益，单位与新控制器不同，
     * 直接套用会把新速度环调成振荡，因此这里明确忽略并在首次收到非零值时告警。
     * 新的可调参数集中在 control_config.h。 */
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

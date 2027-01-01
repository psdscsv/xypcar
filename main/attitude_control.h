// attitude_control.h
// 姿态估计：MPU6050 加速度计 + 陀螺仪互补滤波。
// 新控制方案不再需要“期望俯仰角 → 姿态环 → 电机”的倒立摆平衡环，
// 本模块只负责给出可信的车体俯仰/横滚角、俯仰角速度和偏航角速度。
#ifndef ATTITUDE_CONTROL_H
#define ATTITUDE_CONTROL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化姿态估计：陀螺仪零偏校准 + 初始姿态。
 *        要求上电后车体静止（约 0.6s）。
 * @return true 成功，false 传感器不可用
 */
bool attitude_init(void);

/**
 * @brief 采一次 IMU 并更新姿态滤器（每个控制周期调用）。
 * @return true 本次数据有效；false 表示 I2C 读取失败/数据非法
 */
bool attitude_update(void);

/**
 * @brief 获取相对“竖直零位”的俯仰/横滚角（度）。
 *        pitch 正 = 车体向车头方向倾斜（沿用旧代码约定）。
 */
void attitude_get_angles(float *pitch_deg, float *roll_deg);

/** @brief 俯仰角速度（°/s，已低通） */
float attitude_get_pitch_rate_dps(void);

/** @brief 偏航角速度（°/s，已低通；+Z 逆时针为正，即左转为正） */
float attitude_get_yaw_rate_dps(void);

/**
 * @brief 静止时自动把当前姿态设为竖直零位。
 *        只有 allow=true（轮子停转、电机无输出）时才工作；
 *        内部带“接近竖直 + 连续稳定”判定，避免车被拿起/倾斜时误调零。
 * @param allow 是否允许调零
 */
void attitude_level_calibrate(bool allow);

/** @brief 姿态估计是否已成功初始化 */
bool attitude_is_valid(void);

#ifdef __cplusplus
}
#endif

#endif // ATTITUDE_CONTROL_H

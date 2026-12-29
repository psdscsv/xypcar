// attitude_control.h
#ifndef ATTITUDE_CONTROL_H
#define ATTITUDE_CONTROL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief 初始化姿态控制（MPU6050 已初始化）
     */
    void attitude_init(void);

    /**
     * @brief 获取当前偏航角速度（单位：度/秒）
     * @param yaw_rate 输出偏航角速度
     */
    void attitude_get_yaw_rate(float *yaw_rate);

    /**
     * @brief 姿态与速度/角速度稳定控制（级联控制）
     * @param target_linear_speed   目标线速度 (m/s)
     * @param target_angular_rate   目标转向角速度 (度/秒，正右转)
     * @param current_left_speed    当前左轮线速度 (m/s)
     * @param current_right_speed   当前右轮线速度 (m/s)
     * @param left_out              输出左电机百分比 (-100 ~ 100)
     * @param right_out             输出右电机百分比
     */
    void attitude_stabilize_with_speed(float target_linear_speed, float target_angular_rate,
                                       float current_left_speed, float current_right_speed,
                                       float *left_out, float *right_out);

    /**
     * @brief 通用 PID 参数设置
     * @param flag  1=速度外环, 2=俯仰内环, 3=偏航角速度外环,
     *              4=运动/恢复参数: kp=输出总缩放(CONTROL_OUTPUT_SCALE),
     *                ki=恢复角度阈值 RECOVER_TILT_DEG(°), kd=恢复稳定拍数 RECOVER_STABLE_TICKS
     */
    void attitude_set_pid(float flag, float kp, float ki, float kd);

    void attitude_set_max_pitch(float max_pitch_deg);             // 设置最大期望俯仰角（度）
    void attitude_clean_pid(void);

    void attitude_set_zero_offset(float roll_off, float pitch_off);
    void calibrate_zero_offset(void);

#ifdef __cplusplus
}
#endif

#endif // ATTITUDE_CONTROL_H
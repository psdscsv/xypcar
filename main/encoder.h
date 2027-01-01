// encoder.h
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>

// 编码器原始 PPR（每转脉冲数，未经 4 倍频；新电机为 110）
#define PPR_RAW 110
// 轮子半径（米）
#define WHEEL_RADIUS 0.1f
// 最大线速度（米/秒），仅作保留宏
#define MAX_SPEED 10.0f

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief 初始化编码器（左 GPIO8/9，右 GPIO10/11，4 倍频正交解码）
     */
    bool encoder_init(void);

    /**
     * @brief 获取左右电机累计脉冲计数（已按 ENCODER_*_SIGN 校正，正转增加）
     */
    void encoder_get_pulse(int *left, int *right);

    /**
     * @brief 获取左右轮线速度（m/s，已按 ENCODER_*_SIGN 校正）
     *
     * 需要用固定周期调用（控制环 20ms 一次）。内部使用约 40ms 的滑动窗口
     * 差分脉冲 + 一阶低通，抑制小数脉冲造成的量化噪声。
     */
    void encoder_get_speed(float *left_speed_ms, float *right_speed_ms);

    /**
     * @brief 获取左右轮累计行驶距离（有符号，单位：米，前进为正）
     */
    void encoder_get_distance(float *left_dist_m, float *right_dist_m);

#ifdef __cplusplus
}
#endif

#endif // ENCODER_H

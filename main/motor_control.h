// motor_control.h
// 电机驱动层：DRV8871 × 2（每路一片），IN1/IN2 双输入，无使能脚。
// 控制接口以“电机端目标电压”为单位，由驱动层按实测电池电压换算成占空比，
// 这样电池从 12.6V 掉到 10V 时速度环增益不会跟着变。
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化 GPIO / LEDC / 电池 ADC，并让电机处于 coast（不输出）。 */
void motor_init(void);

/* 设置左右电机的目标端电压（V，正 = 车前进）。内部按电池电压换算并限幅。 */
void motor_set_voltage(float left_volts, float right_volts);

/* 兼容旧接口：按当前电池电压的百分比（-100~100）输出，新控制环不使用。 */
void motor_set_speed(float left_percent, float right_percent);

/* 立即断开输出（H 桥 coast，两输入拉低）。 */
void motor_coast(void);

/* 主动采一次电池电压（8 次平均 + 低通），返回更新后的缓存值。 */
float motor_update_supply_voltage(void);

/* 读取缓存的电池电压（V）。仅 motor_init / motor_update_supply_voltage 会刷新缓存。 */
float motor_read_supply_voltage(void);

/* 当前允许输出的最大电机电压（V，= 电池电压 × 最大占空比）。 */
float motor_max_voltage(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_CONTROL_H

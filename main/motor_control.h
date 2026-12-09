// motor_control.h
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#define MOTOR_DEADZONE_PERCENT   30.0f
#define MOTOR_MIN_COMMAND        0.5f
/**
 * @brief 初始化电机驱动
 *        - 配置 PWM 通道
 *        - 设置使能引脚（GPIO1）为高电平
 *        - 停止电机
 */
void motor_init(void);

/**
 * @brief 设置左右电机速度（百分比）
 * @param left_percent   -100.0 ~ 100.0，正数前进，负数后退
 * @param right_percent  -100.0 ~ 100.0
 */
void motor_set_speed(float left_percent, float right_percent);
/**
 * @brief 读取 12V 主电源电压（47k+10k 分压到 GPIO3/ADC1_CH2）
 *        需先调用 motor_init()
 * @return 电源电压，单位 V；未初始化/读取失败返回 0
 */
float motor_read_supply_voltage(void);
#endif // MOTOR_CONTROL_H
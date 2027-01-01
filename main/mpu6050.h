// mpu6050.h
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

// MPU6050 默认 I2C 地址 (AD0 接地或悬空)
#define MPU6050_ADDR 0x68

    // 初始化 MPU6050（配置 I2C 总线、唤醒传感器、设置量程）
    void mpu6050_init(void);

    // 传感器是否在线（初始化成功）
    bool mpu6050_is_ready(void);

    // 读取三轴加速度数据（单位：g，已做安装旋转修正）
    void mpu6050_read_accel(float *ax, float *ay, float *az);

    // 读取三轴角速度数据（单位：度/秒，已扣除零偏并做安装旋转修正）
    void mpu6050_read_gyro(float *gx, float *gy, float *gz);

    // 同时读取加速度和角速度。返回 true 表示本次 I2C 读取成功。
    bool mpu6050_read_all(float *ax, float *ay, float *az,
                          float *gx, float *gy, float *gz);

    // 校准陀螺仪（读取 100 次求平均，减去零偏；校准期间保持静止）
    void mpu6050_calibrate_gyro(void);

#ifdef __cplusplus
}
#endif

#endif // MPU6050_H
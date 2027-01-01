// control_config.h
// 新底盘控制参数集中配置（改完重新编译烧录生效）
//
// 机械结构：两轮差速、轮子大于底盘、重心在轮轴下方（悬挂摆 / 不倒翁）。
//           车体绕轮轴本身有重力稳定，但轮子加速度可以主动控制俯仰角。
//           本版本恢复旧版级联：速度外环输出期望俯仰角，俯仰内环用陀螺仪
//           角速度做阻尼，把车体稳定在期望倾角，从而控制加速度/避免摆过头。
// 驱动：DRV8871 × 2（每路电机一片），IN1/IN2 双输入，无使能脚，20kHz PWM。
// 单位：速度 m/s，角速度 °/s，电机指令 V（按电池电压换算占空比）。
#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* ============================ 控制循环 ============================ */
#define CONTROL_PERIOD_MS                20       // 50Hz

/* ============================ 姿态级联控制 ============================
 * 速度外环 PI：目标速度误差 -> 期望俯仰角（度）。
 * 注意：本车前进加速时车体向后仰，实测 pitch 为负时是车头前倾；
 *      因此“正值 = 后仰”。正的目标速度误差应给出正的（后仰）期望角，
 *      内环再给轮子正向力矩，这是旧版能稳定的符号关系。
 * 俯仰内环 PD：P 用俯仰角，D 用陀螺仪俯仰角速度，输出左右轮同向力矩。
 */
#define ATT_SPEED_KP_DEG_PER_MS          14.0f    // 速度外环比例：°/ (m/s)
#define ATT_SPEED_KI_DEG_PER_MS2         6.0f     // 速度外环积分：°/ (m/s·s)
#define ATT_SPEED_INTEGRAL_LIMIT         100.0f   // 速度PI积分项原始限幅 (m/s·s)
#define ATT_MAX_PITCH_DEG                30.0f    // 期望俯仰角限幅 °（限制加速度/倾角）
#define ATT_MAX_PITCH_RATE_DPS           120.0f   // 期望俯仰角变化率上限 °/s（旧版稳定配置）
#define ATT_SPEED_BRAKE_ERR_LIMIT_MS     1.0f     // 制动时速度误差限幅 m/s
#define ATT_REVERSE_PITCH_LIMIT_DEG      15.0f    // 反向滑行时的俯仰角限幅 °
#define ATT_REVERSE_STOP_SPEED_MS        0.10f    // 低于此速度才允许反向加速
#define ATT_PITCH_KP_PCT_PER_DEG         2.2f     // 俯仰内环 P：%/°
#define ATT_PITCH_KD_PCT_PER_DPS         0.1f     // 俯仰内环 D：%/(°/s)，用陀螺仪
#define ATT_PITCH_OUT_LIMIT_PERCENT      60.0f    // 俯仰内环输出限幅（旧版防满力翻滚）
#define ATT_OUTPUT_SCALE                 1.0f     // 总输出缩放：旧稳定版不做额外缩小（之前的 0.5 会导致 1m/s 顶不开静摩擦）
#define ATT_YAW_KP_PCT_PER_DPS           0.25f    // 偏航角速度 P：%/（°/s）
#define ATT_YAW_DIFF_LIMIT_PERCENT       40.0f    // 转向差速限幅（旧版防止原地打转）
#define ATT_MAX_OUTPUT_PERCENT           70.0f    // 最终电机百分比限幅（旧版稳定值）
/* 旧电机层的低命令死区补偿。某些电机/驱动在 30% 左右才真正转，
 * 没有它时速度/姿态环会积分到很高才起步并猛冲；需要时可用宏关闭。 */
#define ATT_DEADZONE_ENABLE              1
#define ATT_DEADZONE_PERCENT             30.0f
#define ATT_MIN_COMMAND_PERCENT          0.5f

/* ============================ 低目标 / 粗糙地面起步补偿 ============================
 * 地面静摩擦比架空大很多：1m/s 时速度环给出的期望俯仰角/内环输出可能刚好
 * 顶不开轮子，车体会后仰但轮子不走。检测到“有速度目标、两轮都近静止”
 * 持续一段时间后，在左右轮输出上叠加一个缓慢上升的同向百分比 boost；
 * 轮子一动就慢慢撤掉，让姿态环重新接管。只加最终电机百分比，不冻结姿态环。
 */
#define ATT_START_DEMAND_MS              0.10f   // 目标速度超过此值才要求起步
#define ATT_START_STALL_SPEED_MS         0.03f   // 两轮都低于此速度视为没动
#define ATT_START_RELEASE_SPEED_MS       0.06f   // 任一车轮超过此速度视为已起步
#define ATT_START_DETECT_MS              200      // 持续时间
#define ATT_START_BOOST_PERCENT          25.0f    // 最大叠加百分比（目标1m/s也能顶到约70%总输出）
#define ATT_START_BOOST_UP_PERCENT_PER_S 40.0f    // 上升斜率
#define ATT_START_BOOST_DOWN_PERCENT_PER_S 80.0f  // 撤除斜率

/* ======================================================================
 * 以下“旧速度环 / 起步补偿 / 输出电压斜率 / 偏航 PI”参数在姿态级联版本中
 * 不再使用，仅保留历史配置参考。当前可调参数是上面的 ATT_* 和本节的
 * CTRL_MAX_SPEED_MS / CTRL_MAX_TURN_DPS。
 * ====================================================================== */

/* ============================ 指令限幅 / 加速度上限 ============================ */
extern float CTRL_MAX_SPEED_MS;                     // 目标线速度硬限幅（App 满杆可到 2.0）
#define CTRL_MAX_TURN_DPS                120.0f   // 目标偏航角速度硬限幅（协议最大 100）
// 速度目标加速度上限：2 m/s 目标如果直接阶跃，扭矩/加速度过大会让重心在轮轴下方的
// 车体大幅摆动甚至触发 70° 保护；这里先限制目标速度的加速度，再由下面的输出电压
// 变化率限制扭矩变化速度。两者同时生效：加速度限幅决定"能有多快"，输出斜率决定
// "扭矩上升有多猛"。
extern float CTRL_SPEED_ACCEL_MS2;     // 加速上限（2 m/s 约需 2.5s）
extern float CTRL_SPEED_BRAKE_MS2;     // 减速 / 反向上限
#define CTRL_TURN_ACCEL_DPS2             150.0f   // 转向目标斜率

/* ============================ 轮速 PI（左右轮各一路） ============================ */
// 输出单位是电机端电压 V。初始值偏保守，先保证不振荡，再按手感加大。
extern float WHEEL_SPEED_KP;     // V / (m/s)
extern float WHEEL_SPEED_KI;    // V / (m/s·s)
extern float WHEEL_SPEED_INTEGRAL_LIMIT_V;     // 积分项输出的电压上限
// 速度环 P/I 使用的误差限幅：大误差时不要把扭矩瞬间拉满，避免粗糙路面卡住后猛冲。
#define WHEEL_SPEED_ERR_LIMIT_MS         1.0f     // m/s

/* ============================ 起步 / 静摩擦补偿 ============================ */
// 粗糙地面（跑道）起步时轮子可能被静摩擦卡住。检测到目标要求运动、但两轮都接近
// 静止时，冻结速度给定 v_ramp 和速度环积分，改用缓慢上升的起步电压去"顶"静摩擦；
// 轮子一旦开始动就撤掉起步电压，恢复加速度限制和正常 PI。
// 目的：避免"完全不动 → 积分越攒越大 → 突然大扭矩 → 车体大倾角/保护"的循环。
extern float WHEEL_START_BOOST_MAX_V;        // 起步补偿最大电压 V
extern float WHEEL_START_BOOST_UP_V_PER_S;   // 起步补偿上升斜率 V/s
extern float WHEEL_START_BOOST_DOWN_V_PER_S; // 起步补偿撤除斜率 V/s
#define WHEEL_START_DEMAND_MS            0.08f    // 目标速度超过此值才认为要求运动
#define WHEEL_START_STALL_SPEED_MS       0.03f    // 两轮都低于此速度视为没动
#define WHEEL_START_DETECT_MS            200      // 连续多久判为卡住/起步
#define WHEEL_START_RELEASE_SPEED_MS     0.06f    // 任一车轮超过此速度认为已起步

/* ============================ 电机输出电压变化率限制 ============================ */
// 在目标加速度上限之外，再限制最终加到电机上的电压变化率（扭矩变化率）。
// 单位 V/s；每个 20ms 控制拍最多变化 (斜率 × 0.02) V。
// 起始建议：6/12。车体前后摆动太大 -> 降到 4/8；响应仍慢 -> 加到 8/16。
#define WHEEL_VOLTAGE_SLEW_UP_V_PER_S    6.0f     // 输出电压上升斜率 V/s
#define WHEEL_VOLTAGE_SLEW_DOWN_V_PER_S  12.0f    // 输出电压下降/回零斜率 V/s
// 静摩擦前馈：低速时给一个平滑的“起步电压”，弥补没有死区补偿的问题。
#define WHEEL_FRICTION_FF_V              0.5f     // V，0 = 关闭
#define WHEEL_FRICTION_FF_KNEE_MS        0.05f    // m/s，tanh 平滑拐点

/* ============================ 偏航角速度 PI ============================ */
// 误差单位 °/s，输出单位 m/s（左右轮差速）。
// 目标偏航为正 = 逆时针（左转），与 MPU6050 +Z 一致；
// BLE / ESP-NOW 的“右转”输入已经被换算成负的目标偏航。
#define YAW_RATE_KP                      0.004f   // (m/s) / (°/s)
#define YAW_RATE_KI                      0.015f   // (m/s) / (°/s·s)
#define YAW_RATE_INTEGRAL_LIMIT_MS       0.25f    // 积分项输出的差速上限 m/s
#define YAW_DIFF_LIMIT_MS                0.50f    // 总差速上限 m/s

/* ============================ 悬挂摆主动阻尼 ============================ */
// 把“车体前倾角”按比例加到轮速给定上：v_ref = v_ramp + K * pitch(rad)。
// 车体向前摆（pitch>0）时轮子向前加速度，把轮轴带回重心正下方，抑制摆动。
// 0 = 关闭。单位 (m/s)/rad；典型可试 0.1 ~ 0.5。
#define SWING_DAMP_GAIN_MS_PER_RAD       0.30f
#define SWING_DAMP_LIMIT_MS              0.40f    // 阻尼项最大速度偏置

/* ============================ 驻车 / 怠速 ============================ */
// 目标为零且轮子基本停住时直接断输出（coast），避免编码器量化噪声
// 被速度环放大成电机嗡嗡抖动。
#define IDLE_TARGET_SPEED_MS             0.02f
#define IDLE_TARGET_YAW_DPS              2.0f
#define IDLE_MEASURED_SPEED_MS           0.03f

/* ============================ IMU / 姿态 ============================ */
#define IMU_COMP_FILTER_ALPHA            0.98f    // 互补滤波：越大越信陀螺
// 旧版姿态内环直接使用陀螺仪角速度；低通会显著降低内环 D 的相位裕度。
// 1.0 = 不做额外低通。如果实车陀螺噪声明显，再改为 0.7~0.9 折中。
#define IMU_YAW_RATE_LPF_ALPHA           1.0f
#define IMU_PITCH_RATE_LPF_ALPHA         1.0f
// 坐标符号校正：实测车头向下倾斜时 pitch 为负，即 pitch 正值 = 车体后仰。
// 不要按“前倾为正”去改这个符号，否则姿态级联的符号会反。
#define IMU_PITCH_SIGN                   (+1.0f)
#define IMU_YAW_SIGN                     (+1.0f)
// 静止自动调零：仅在轮子停转、电机无输出、接近竖直且姿态稳定时更新零位。
#define IMU_LEVEL_CAL_MAX_TILT_DEG       20.0f
#define IMU_LEVEL_CAL_STABLE_TICKS       25       // 25 × 20ms = 0.5s
#define IMU_LEVEL_CAL_ANGLE_EPS_DEG      0.05f    // 每拍角度变化阈值

/* ============================ 倾倒 / 传感器保护 ============================ */
#define TILT_STOP_DEG                    70.0f    // 超过即断开输出（车被拿起/放倒）
#define TILT_RECOVER_DEG                 20.0f    // 回到此角度内才开始计时恢复
#define TILT_RECOVER_HOLD_MS             500      // 稳定保持后自动恢复

/* ============================ 超速 / 方向接反保护 ============================ */
// 如果电机/编码器方向符号接反，速度环会正反馈：轮子越转越快直到空载转速
// （手机可能显示 9~10 m/s）。实测轮速超过该上限立即 coast 并锁存，直到油门回中
// 且轮子停稳后才解除。上限必须高于正常目标速度，留出超调余量。
#define SPEED_FAULT_LIMIT_MS             (CTRL_MAX_SPEED_MS + 2.0f)
#define SPEED_FAULT_RELEASE_MS           500      // 油门回中 + 轮子停稳判定时间

/* ============================ 编码器测速 ============================ */
#define ENCODER_SPEED_WINDOW_MS          40       // 差分脉冲窗口（20ms 控制拍取 2 拍）
#define ENCODER_SPEED_LPF_ALPHA          0.50f
// 方向：与电机正转（车前进）一致为正。右轮沿用旧硬件的取反。
#define ENCODER_LEFT_SIGN                (+1)
#define ENCODER_RIGHT_SIGN               (-1)

/* ============================ 电机 / 电源 ============================ */
// 方向：正电压 = 车前进。若某个轮子反转，改这里（不要改接线后忘记同步编码器符号）。
#define MOTOR_LEFT_INVERT                1
#define MOTOR_RIGHT_INVERT               0
// 左右输出微调（1.0 = 不补偿），补偿两路驱动/电机个体差异
// 实测架空 3m/s：左 3.3、右 2.7；对调轮子后仍左快，说明左侧电机/减速箱/编码器/驱动通道偏强。
#define MOTOR_LEFT_TRIM                  0.90f
#define MOTOR_RIGHT_TRIM                 1.00f
#define MOTOR_MAX_DUTY_FRACTION          0.95f    // 最大占空比
#define MOTOR_NOMINAL_VBAT               12.0f    // ADC 无效时的兜底电压
#define MOTOR_MIN_TRUSTED_VBAT           5.0f     // 低于此值认为 ADC 不可信
#define MOTOR_MAX_TRUSTED_VBAT           30.0f    // 高于此值认为 ADC 不可信
#define MOTOR_BATTERY_UPDATE_MS          200      // 电池电压刷新周期

/* ============================ 调试日志 ============================ */
#define CONTROL_DEBUG_LOG                1        // 1 = 每 500ms 打印一行控制量
#define CONTROL_DEBUG_PERIOD_MS          500

#endif // CONTROL_CONFIG_H

// car_control.c
// 悬挂摆两轮底盘控制；恢复“速度外环 -> 俯仰内环(陀螺仪 D)”的级联。
//
// 本车重心在轮轴下方，前进加速时车体向后仰；实测 pitch 正方向 = 后仰。
// 所以目标速度误差为正 -> 期望 pitch 为正（后仰）-> 俯仰内环给正向轮矩。
// 俯仰内环用 pitch 角做 P、陀螺仪 pitch 角速度做 D，主动把车体稳定在期望倾角，
// 以此控制加速度、避免车体摆过头。这个结构与旧版“姿态环+速度环”一致。
//
// 速度外环 PI 输出的是期望俯仰角，不是轮速；不要再用目标速度斜坡/输出斜率
// 叠加在它上面，否则又把姿态环的快速响应压慢。
#include "car_control.h"
#include "control_config.h"
#include "motor_control.h"
#include "encoder.h"
#include "attitude_control.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>
#include <math.h>

static const char *TAG = "CarCtrl";

/* control_config.h 现在把它声明为 extern；默认限幅仍为 3.0 m/s。 */
float CTRL_MAX_SPEED_MS = 3.0f;

float speed = 0.0f;       /* 左轮线速度，供遥测 */
float turn_rate = 0.0f;   /* 右轮线速度，供遥测 */

static car_control_params_t s_params = {
    .stop         = 1,
    .target_speed = 0.0f,
    .target_turn  = 0.0f,
    .pid_flag     = 0.0f,
    .pid_kp       = 0.0f,
    .pid_ki       = 0.0f,
    .pid_kd       = 0.0f,
    .source       = CAR_CTRL_SOURCE_OTHER,
};

static SemaphoreHandle_t s_params_mutex = NULL;

/* BLE 持续下发有效运动/停止指令时，ESP-NOW 摇杆包不能覆盖它。
 * 遥控急停（stop=1）不受此优先级影响，并且会锁住 BLE。 */
#define BLE_PRIORITY_WINDOW_MS 300

static volatile bool s_espnow_stop_latched = false;
static bool s_have_ble_update = false;
static uint32_t s_last_ble_update_ms = 0;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/* 速度外环 PI：输入速度误差 (m/s)，输出期望俯仰角 (度)。 */
typedef struct {
    float integ;       /* 原始积分：误差(m/s) × 时间(s) */
    float prev_target; /* 上一次目标，用于目标过零/换向清积分 */
} speed_pi_t;

static void speed_pi_reset(speed_pi_t *p)
{
    p->integ = 0.0f;
    p->prev_target = 0.0f;
}

static float speed_pi_step(speed_pi_t *p, float target, float meas, float dt,
                           float err_limit)
{
    float err = target - meas;
    if (err_limit > 0.0f) {
        err = clampf(err, -err_limit, err_limit);
    }

    /* 旧版行为：目标为 0 或换向时清积分，只保留比例项，防止反向时倾角过冲。 */
    const bool reset = fabsf(target) < 1e-3f ||
                       (p->prev_target * target < 0.0f);
    if (reset) {
        p->integ = 0.0f;
        p->prev_target = target;
        return ATT_SPEED_KP_DEG_PER_MS * err;
    }

    p->integ += err * dt;
    p->integ = clampf(p->integ,
                      -ATT_SPEED_INTEGRAL_LIMIT,
                      ATT_SPEED_INTEGRAL_LIMIT);
    p->prev_target = target;

    return ATT_SPEED_KP_DEG_PER_MS * err +
           ATT_SPEED_KI_DEG_PER_MS2 * p->integ;
}

#if ATT_DEADZONE_ENABLE
/* 旧电机层的低命令线性补偿：10% 命令以下映射到 [死区+1%, 35%]，
 * 更大命令线性映射到 [35%, 100%]。本车静摩擦较大，没有它时内环会
 * 积分到很高才起步并突然冲出去。 */
static float apply_deadzone_compensation(float percent)
{
    if (fabsf(percent) < ATT_MIN_COMMAND_PERCENT) return 0.0f;

    const float sign = (percent > 0.0f) ? 1.0f : -1.0f;
    const float mag = fabsf(percent);
    const float comp_start = 10.0f;

    /* 旧版稳定做法：10% 以下不补偿死区，直接线性输出。
     * 平衡点附近只需要 1~5% 的微调；如果也补到 30%，会变成 bang-bang 抖动。
     * 只有命令超过 10% 后才线性映射到 [死区, 100%]。 */
    if (mag < comp_start) {
        return sign * mag;
    }

    float comp = ATT_DEADZONE_PERCENT +
                 (mag - comp_start) * (100.0f - ATT_DEADZONE_PERCENT) /
                                    (100.0f - comp_start);
    return sign * clampf(comp, 0.0f, 100.0f);
}
#endif

static void control_task(void *pvParameters)
{
    (void)pvParameters;

    car_control_params_t params;

    speed_pi_t speed_pi = {0};
    float    pitch_target_prev = 0.0f;   /* 期望俯仰角斜率限制状态 */
    float    start_boost_percent = 0.0f; /* 低速起步叠加的电机百分比 */
    float    start_stall_s = 0.0f;

    bool     tilt_latched = false;
    int64_t  tilt_recover_since_us = 0;

    bool     speed_fault = false;
    int64_t  speed_fault_release_since_us = 0;

    int64_t  last_us       = esp_timer_get_time();
    uint32_t last_batt_ms  = now_ms();
    uint32_t last_debug_ms = now_ms();
    uint32_t last_imu_log_ms = 0;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        const int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) * 1e-6f;
        last_us = now_us;
        if (dt <= 0.0f || dt > 0.10f) dt = CONTROL_PERIOD_MS * 0.001f;

        const uint32_t ms_now = now_ms();

        car_control_get_params(&params);

        /* ---------------- 传感器 ---------------- */
        const bool imu_ok = attitude_update();

        float v_left = 0.0f, v_right = 0.0f;
        encoder_get_speed(&v_left, &v_right);
        speed = v_left;
        turn_rate = v_right;

        float pitch_raw = 0.0f, roll_raw = 0.0f;
        attitude_get_angles(&pitch_raw, &roll_raw);
        const float pitch_deg  = IMU_PITCH_SIGN * pitch_raw;
        const float pitch_rate = IMU_PITCH_SIGN * attitude_get_pitch_rate_dps();
        const float yaw_meas   = IMU_YAW_SIGN * attitude_get_yaw_rate_dps();
        const float tilt_deg   = fmaxf(fabsf(pitch_raw), fabsf(roll_raw));

        /* ---------------- 电池电压（低速刷新，仅控制任务访问 ADC） ---------------- */
        if ((uint32_t)(ms_now - last_batt_ms) >= MOTOR_BATTERY_UPDATE_MS) {
            last_batt_ms = ms_now;
            motor_update_supply_voltage();
        }

        /* ---------------- 倾倒保护（车被拿起 / 侧翻时断输出） ---------------- */
        if (imu_ok) {
            if (tilt_deg > TILT_STOP_DEG) {
                if (!tilt_latched) {
                    ESP_LOGW(TAG, "Tilt %.1f deg > %.1f deg, output disabled",
                             tilt_deg, TILT_STOP_DEG);
                }
                tilt_latched = true;
                tilt_recover_since_us = 0;
            } else if (tilt_latched) {
                if (tilt_deg < TILT_RECOVER_DEG) {
                    if (tilt_recover_since_us == 0) {
                        tilt_recover_since_us = now_us ? now_us : 1;
                    }
                    if (now_us - tilt_recover_since_us >=
                        (int64_t)TILT_RECOVER_HOLD_MS * 1000LL) {
                        tilt_latched = false;
                        tilt_recover_since_us = 0;
                        ESP_LOGI(TAG, "Upright again (tilt %.1f deg), output enabled", tilt_deg);
                    }
                } else {
                    tilt_recover_since_us = 0;
                }
            }
        }

        if (!imu_ok && (uint32_t)(ms_now - last_imu_log_ms) >= 1000) {
            last_imu_log_ms = ms_now;
            ESP_LOGE(TAG, "IMU update failed, output disabled");
        }

        /* ---------------- 超速 / 方向接反保护 ---------------- */
        if (!speed_fault && !params.stop && imu_ok && !tilt_latched &&
            (fabsf(v_left) > SPEED_FAULT_LIMIT_MS || fabsf(v_right) > SPEED_FAULT_LIMIT_MS)) {
            speed_fault = true;
            speed_fault_release_since_us = 0;
            ESP_LOGE(TAG,
                     "Wheel overspeed (L=%.2f R=%.2f m/s, limit=%.2f): output disabled. "
                     "Check MOTOR_*_INVERT / ENCODER_*_SIGN and attitude-loop gains",
                     v_left, v_right, SPEED_FAULT_LIMIT_MS);
        }
        if (speed_fault) {
            const bool command_centered =
                fabsf(params.target_speed) < IDLE_TARGET_SPEED_MS &&
                fabsf(params.target_turn) < IDLE_TARGET_YAW_DPS;
            const bool wheels_stopped =
                fabsf(v_left) < IDLE_MEASURED_SPEED_MS &&
                fabsf(v_right) < IDLE_MEASURED_SPEED_MS;

            if (command_centered && wheels_stopped) {
                if (speed_fault_release_since_us == 0) {
                    speed_fault_release_since_us = now_us ? now_us : 1;
                }
                if (now_us - speed_fault_release_since_us >=
                    (int64_t)SPEED_FAULT_RELEASE_MS * 1000LL) {
                    speed_fault = false;
                    speed_fault_release_since_us = 0;
                    ESP_LOGW(TAG, "Overspeed fault cleared (throttle centered, wheels stopped)");
                }
            } else {
                speed_fault_release_since_us = 0;
            }
        }

        const bool enabled = !params.stop && imu_ok && !tilt_latched && !speed_fault;

        float pitch_target = 0.0f;
        float left_percent = 0.0f;
        float right_percent = 0.0f;

        if (!enabled) {
            motor_coast();
            speed_pi_reset(&speed_pi);
            pitch_target_prev = 0.0f;
            start_boost_percent = 0.0f;
            start_stall_s = 0.0f;

            const bool wheels_still = fabsf(v_left) < IDLE_MEASURED_SPEED_MS &&
                                      fabsf(v_right) < IDLE_MEASURED_SPEED_MS;
            attitude_level_calibrate(imu_ok && wheels_still);
        } else {
            const float v_target   = clampf(params.target_speed, -CTRL_MAX_SPEED_MS, CTRL_MAX_SPEED_MS);
            const float yaw_target = clampf(params.target_turn, -CTRL_MAX_TURN_DPS, CTRL_MAX_TURN_DPS);
            const float v_avg = 0.5f * (v_left + v_right);

            const bool idle = fabsf(v_target) < IDLE_TARGET_SPEED_MS &&
                              fabsf(yaw_target) < IDLE_TARGET_YAW_DPS &&
                              fabsf(v_left) < IDLE_MEASURED_SPEED_MS &&
                              fabsf(v_right) < IDLE_MEASURED_SPEED_MS;

            if (idle) {
                motor_coast();
                speed_pi_reset(&speed_pi);
                pitch_target_prev = 0.0f;
                start_boost_percent = 0.0f;
                start_stall_s = 0.0f;
                attitude_level_calibrate(true);
            } else {
                attitude_level_calibrate(false);

                /* ================= 起步静摩擦补偿 =================
                 * 地面 1m/s 时速度环的期望俯仰角不够顶开静摩擦。只在这种情况下
                 * 叠加上升的同向电机百分比 boost；轮子一动就撤，不冻结速度/姿态环。 */
                const bool start_demand = fabsf(v_target) > ATT_START_DEMAND_MS;
                const bool start_stalled = fabsf(v_left) < ATT_START_STALL_SPEED_MS &&
                                           fabsf(v_right) < ATT_START_STALL_SPEED_MS;
                const bool start_moving = fabsf(v_left) > ATT_START_RELEASE_SPEED_MS ||
                                          fabsf(v_right) > ATT_START_RELEASE_SPEED_MS;

                if (!start_demand) {
                    start_stall_s = 0.0f;
                    start_boost_percent = fmaxf(
                        0.0f,
                        start_boost_percent - ATT_START_BOOST_DOWN_PERCENT_PER_S * dt);
                } else {
                    if (start_stalled) {
                        start_stall_s += dt;
                    } else {
                        start_stall_s = 0.0f;
                    }

                    if (start_moving || !start_stalled) {
                        start_boost_percent = fmaxf(
                            0.0f,
                            start_boost_percent - ATT_START_BOOST_DOWN_PERCENT_PER_S * dt);
                    } else if (start_stall_s >= (float)ATT_START_DETECT_MS * 0.001f) {
                        start_boost_percent = fminf(
                            ATT_START_BOOST_PERCENT,
                            start_boost_percent + ATT_START_BOOST_UP_PERCENT_PER_S * dt);
                    }
                }

                const float start_boost_cmd =
                    start_demand
                        ? ((v_target >= 0.0f) ? start_boost_percent : -start_boost_percent)
                        : 0.0f;

                /* ================= 速度外环：速度误差 -> 期望俯仰角 ================= */
                const float speed_err = v_target - v_avg;
                const bool braking = (speed_err * v_avg < 0.0f);
                const float err_limit = braking ? ATT_SPEED_BRAKE_ERR_LIMIT_MS : 0.0f;

                float pitch_raw_cmd = speed_pi_step(&speed_pi, v_target, v_avg, dt, err_limit);

                float pitch_limit = ATT_MAX_PITCH_DEG;
                const bool reversing = (v_target * v_avg < 0.0f) &&
                                       (fabsf(v_avg) > ATT_REVERSE_STOP_SPEED_MS);
                if (reversing) {
                    pitch_limit = fminf(pitch_limit, ATT_REVERSE_PITCH_LIMIT_DEG);
                }

                const float pitch_limited = clampf(pitch_raw_cmd, -pitch_limit, pitch_limit);

                /* 旧版稳定配置：期望俯仰角本身按 120°/s 限速，避免内环突然满力。
                 * 目标误差很大时也逐步抬高期望角，而不是一上来就要 30°。 */
                const float max_pitch_step = ATT_MAX_PITCH_RATE_DPS * dt;
                pitch_target = clampf(pitch_limited,
                                      pitch_target_prev - max_pitch_step,
                                      pitch_target_prev + max_pitch_step);
                pitch_target_prev = pitch_target;

                /* 期望角被限幅或限速时反算积分，防止速度环积分继续涨。 */
                if (pitch_target != pitch_raw_cmd && fabsf(ATT_SPEED_KI_DEG_PER_MS2) > 1e-6f) {
                    speed_pi.integ -= (pitch_raw_cmd - pitch_target) / ATT_SPEED_KI_DEG_PER_MS2;
                    speed_pi.integ = clampf(speed_pi.integ,
                                            -ATT_SPEED_INTEGRAL_LIMIT,
                                            ATT_SPEED_INTEGRAL_LIMIT);
                }

                /* ================= 俯仰内环 PD（D 用陀螺仪角速度） ================= */
                /* pitch 正 = 后仰；期望后仰 -> 轮子正向力矩；后仰加快时 D 项减小力矩。 */
                const float pitch_err = pitch_target - pitch_deg;
                float pitch_corr = ATT_PITCH_KP_PCT_PER_DEG * pitch_err -
                                   ATT_PITCH_KD_PCT_PER_DPS * pitch_rate;
                pitch_corr = clampf(pitch_corr,
                                    -ATT_PITCH_OUT_LIMIT_PERCENT,
                                    ATT_PITCH_OUT_LIMIT_PERCENT);

                /* ================= 偏航角速度外环 P -> 左右差速 ================= */
                const float yaw_err = yaw_target - yaw_meas;
                float diff_percent = ATT_YAW_KP_PCT_PER_DPS * yaw_err;
                diff_percent = clampf(diff_percent,
                                      -ATT_YAW_DIFF_LIMIT_PERCENT,
                                      ATT_YAW_DIFF_LIMIT_PERCENT);

                float left  = pitch_corr - diff_percent;
                float right = pitch_corr + diff_percent;
                left  *= ATT_OUTPUT_SCALE;
                right *= ATT_OUTPUT_SCALE;
                left  = clampf(left,  -ATT_MAX_OUTPUT_PERCENT, ATT_MAX_OUTPUT_PERCENT);
                right = clampf(right, -ATT_MAX_OUTPUT_PERCENT, ATT_MAX_OUTPUT_PERCENT);

#if ATT_DEADZONE_ENABLE
                left  = apply_deadzone_compensation(left);
                right = apply_deadzone_compensation(right);
#endif
                if (start_demand) {
                    left  += start_boost_cmd;
                    right += start_boost_cmd;
                }
                left  = clampf(left,  -ATT_MAX_OUTPUT_PERCENT, ATT_MAX_OUTPUT_PERCENT);
                right = clampf(right, -ATT_MAX_OUTPUT_PERCENT, ATT_MAX_OUTPUT_PERCENT);

                motor_set_speed(left, right);
                left_percent = left;
                right_percent = right;
            }
        }

        /* ---------------- 调试日志（限频） ---------------- */
#if CONTROL_DEBUG_LOG
        if ((uint32_t)(ms_now - last_debug_ms) >= CONTROL_DEBUG_PERIOD_MS) {
            last_debug_ms = ms_now;
            ESP_LOGI(TAG,
                     "tgt v=%.2f yaw=%.1f | pitch_tgt=%.1f pitch=%.1f rate=%.0f | "
                     "meas=%.2f/%.2f | out=%.1f/%.1f%% boost=%.0f%% | vbat=%.2f%s",
                     params.target_speed, params.target_turn,
                     pitch_target, pitch_deg, pitch_rate,
                     v_left, v_right, left_percent, right_percent,
                     start_boost_percent,
                     motor_read_supply_voltage(),
                     enabled ? "" : " [off]");
        }
#endif

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

void car_control_init(void)
{
    s_params_mutex = xSemaphoreCreateMutex();
    if (s_params_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return;
    }

    if (!attitude_is_valid()) {
        ESP_LOGE(TAG, "Attitude estimator invalid: motor output will stay disabled");
    }

    xTaskCreate(control_task, "car_ctrl", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Control initialized: speed PI -> pitch PD (gyro rate) -> motor");
}

void car_control_update_params(const car_control_params_t *params)
{
    if (params == NULL || s_params_mutex == NULL) return;

    car_control_params_t local = *params;
    const uint32_t now = now_ms();

    /* 非法数值统一归零，避免 NaN 传播到电机输出 */
    if (!isfinite(local.target_speed)) local.target_speed = 0.0f;
    if (!isfinite(local.target_turn))  local.target_turn  = 0.0f;
    local.target_speed = clampf(local.target_speed, -CTRL_MAX_SPEED_MS, CTRL_MAX_SPEED_MS);
    local.target_turn  = clampf(local.target_turn,  -CTRL_MAX_TURN_DPS, CTRL_MAX_TURN_DPS);

    /* 来源优先级状态与 s_params 用同一把锁保护：
     * BLE 回调、ESP-NOW 接收回调和看门狗任务可能并发调用本函数。 */
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);

    if (local.source == CAR_CTRL_SOURCE_ESPNOW) {
        if (local.stop) {
            /* 遥控急停锁存：即使 BLE 之后继续发包也必须保持停车。 */
            s_espnow_stop_latched = true;
        } else {
            s_espnow_stop_latched = false;
            if (s_have_ble_update &&
                (uint32_t)(now - s_last_ble_update_ms) < BLE_PRIORITY_WINDOW_MS) {
                /* 模型导航/BLE 遥控正在控制，忽略 ESP-NOW 摇杆和空闲包。 */
                xSemaphoreGive(s_params_mutex);
                ESP_LOGD(TAG, "Ignore ESP-NOW motion: BLE control is active");
                return;
            }
        }
    } else if (local.source == CAR_CTRL_SOURCE_ESPNOW_TIMEOUT) {
        /* 遥控掉线保护产生的停车：只停一次，不锁 BLE，允许手机接管。 */
    } else {
        /* 只有真正的运动/停止指令才算“BLE 正在控制”。
         * 遥控页面空闲时发送的 0 速度保持包不应长期抢占 ESP-NOW 遥控权。 */
        const bool ble_active_command =
            local.stop ||
            fabsf(local.target_speed) > 0.001f ||
            fabsf(local.target_turn) > 0.001f;
        if (ble_active_command) {
            s_have_ble_update = true;
            s_last_ble_update_ms = now;
        }
        if (s_espnow_stop_latched) {
            local.stop = 1;
            local.target_speed = 0.0f;
            local.target_turn = 0.0f;
        }
    }

    s_params = local;
    xSemaphoreGive(s_params_mutex);

    /* 在线 PID 包暂不映射到姿态级联：旧 App 的字段语义（倒立摆/新速度环）容易
     * 和现在的“速度->俯仰->内环”混淆。参数改 control_config.h 顶部后重新编译。 */
    ESP_LOGD(TAG,
             "Params: stop=%d v=%.2f m/s, yaw=%.1f dps (src=%u)",
             local.stop, local.target_speed, local.target_turn, (unsigned)local.source);
}

void car_control_get_params(car_control_params_t *params)
{
    if (params == NULL) return;
    if (s_params_mutex == NULL) {
        memset(params, 0, sizeof(*params));
        return;
    }
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    *params = s_params;
    xSemaphoreGive(s_params_mutex);
}

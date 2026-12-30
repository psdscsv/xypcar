#include "motor_control.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"      
#include "esp_adc/adc_cali.h"         
#include "esp_adc/adc_cali_scheme.h"    
#include "esp_log.h"
#include <math.h>

static const char *TAG = "MOTOR";

// ========== 电机引脚 ==========
#define M1_IN1_GPIO 4
#define M1_IN2_GPIO 5
#define M2_IN3_GPIO 6
#define M2_IN4_GPIO 7

#define MAX_MOTOR_OUTPUT_PERCENT  90.0f   /* 最终 PWM 最大百分比（原 70，提到 90 释放加速能力） */

/* 左右通道输出微调（1.0 = 不补偿）：
 * 实测 M1/左路(GPIO4/5, CH1) 输出比 M2/右路(GPIO6/7, CH2) 低约 13%，
 * 在死区补偿之后、最大输出限幅之前对 M1 指令做放大补偿。
 * 若调整后变成向左偏，可适当减小；若仍偏左，可适当增大（如 1.20~1.25）。 */
#define MOTOR_OUTPUT_TRIM_M1  1.00f
#define MOTOR_OUTPUT_TRIM_M2  1.05f

// ========== 12V 电压检测 ==========
// 12V --[47k]--+--[10k]-- GND
//              |
//            GPIO3 (ESP32-S3: ADC1_CH2)
#define VBAT_ADC_UNIT        ADC_UNIT_1
#define VBAT_ADC_CHANNEL     ADC_CHANNEL_2       // GPIO3
#define VBAT_ADC_ATTEN       ADC_ATTEN_DB_12
#define VBAT_ADC_BITWIDTH    ADC_BITWIDTH_12
#define VBAT_R_TOP_K         47.0f
#define VBAT_R_BOT_K         10.0f
#define VBAT_DIV_RATIO       ((VBAT_R_TOP_K + VBAT_R_BOT_K) / VBAT_R_BOT_K)  // 5.7
#define VBAT_AVG_SAMPLES     8

// ========== LEDC 配置（原样保留）==========
#define LEDC_TIMER LEDC_TIMER_0
#define LEDC_MODE  LEDC_LOW_SPEED_MODE
#define LEDC_FREQ_HZ     20000
#define LEDC_DUTY_RES    LEDC_TIMER_8_BIT
#define CH_M1_FWD LEDC_CHANNEL_0
#define CH_M1_REV LEDC_CHANNEL_1
#define CH_M2_FWD LEDC_CHANNEL_2
#define CH_M2_REV LEDC_CHANNEL_3

// ADC 句柄
static adc_oneshot_unit_handle_t s_adc_handle  = NULL;
static adc_cali_handle_t         s_cali_handle = NULL;
static bool                      s_cali_ready  = false;

static void battery_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = VBAT_ADC_UNIT,
        .clk_src  = ADC_RTC_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = VBAT_ADC_ATTEN,
        .bitwidth = VBAT_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, VBAT_ADC_CHANNEL, &chan_cfg));

    // 校准（ESP32-S3 支持 curve fitting）
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = VBAT_ADC_UNIT,
        .chan     = VBAT_ADC_CHANNEL,
        .atten    = VBAT_ADC_ATTEN,
        .bitwidth = VBAT_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle) == ESP_OK) {
        s_cali_ready = true;
        ESP_LOGI(TAG, "Battery ADC calibrated (curve fitting)");
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id  = VBAT_ADC_UNIT,
        .chan     = VBAT_ADC_CHANNEL,
        .atten    = VBAT_ADC_ATTEN,
        .bitwidth = VBAT_ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali_handle) == ESP_OK) {
        s_cali_ready = true;
        ESP_LOGI(TAG, "Battery ADC calibrated (line fitting)");
    }
#endif
    if (!s_cali_ready) {
        ESP_LOGW(TAG, "ADC calibration unavailable, fallback to 3.3V/4095 approx");
    }
    ESP_LOGI(TAG, "Battery ADC ready: ADC1 ch2 (GPIO3), ratio=%.2f", VBAT_DIV_RATIO);
}

float motor_read_supply_voltage(void)
{
    if (s_adc_handle == NULL) return 0.0f;

    int sum_mv = 0;
    int valid  = 0;
    for (int i = 0; i < VBAT_AVG_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, VBAT_ADC_CHANNEL, &raw) != ESP_OK) {
            continue;
        }
        int mv = 0;
        if (s_cali_ready && adc_cali_raw_to_voltage(s_cali_handle, raw, &mv) == ESP_OK) {
            sum_mv += mv;
            valid++;
        } else if (!s_cali_ready) {
            sum_mv += (int)((float)raw * 3300.0f / 4095.0f + 0.5f);
            valid++;
        }
    }
    if (valid == 0) return 0.0f;

    float v_adc = ((float)sum_mv / (float)valid) / 1000.0f;  // mV → V
    return v_adc * VBAT_DIV_RATIO;
}

/**
 * @brief 死区补偿
 *  - 0.5% 以下视为 0，避免悬空噪声
 *  - 0.5% ~ 10% 线性映射到 31% ~ 35%（刚好越过物理死区），
 *    保证小控制量也能让轮子转起来，消除"低速指令车不动"的陷阱
 *  - 10% ~ 100% 线性映射到 35% ~ 100%
 *
 *  说明：原实现在 <10% 时不做补偿直接输出，而电机物理死区约 30%，
 *  导致 0.3 m/s 以下的目标速度根本无法起步，必须把指令加到很大才有反应。
 */
static float apply_deadzone_compensation(float percent)
{
    if (fabsf(percent) < MOTOR_MIN_COMMAND) return 0.0f;

    float sign = (percent > 0.0f) ? 1.0f : -1.0f;
    float mag  = fabsf(percent);

    const float COMP_START = 10.0f;
    const float MIN_EFF    = MOTOR_DEADZONE_PERCENT + 1.0f;   // 31%，保证能转
    const float SMALL_END  = 35.0f;                           // 10% 命令 → 35%

    float comp;
    if (mag < COMP_START) {
        /* 小命令区：线性映射到 [MIN_EFF, SMALL_END]，不落进死区 */
        float t = (mag - MOTOR_MIN_COMMAND) / (COMP_START - MOTOR_MIN_COMMAND);
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        comp = MIN_EFF + t * (SMALL_END - MIN_EFF);
    } else {
        /* 大命令区：线性映射到 [SMALL_END, 100] */
        comp = SMALL_END + (mag - COMP_START) * (100.0f - SMALL_END)
                                        / (100.0f - COMP_START);
    }

    if (comp > 100.0f) comp = 100.0f;
    return sign * comp;
}

/**
 * @brief 内部函数：将百分比转换为占空比值（0-255）
 */
static int percent_to_duty(float percent)
{
    if (percent < 0)
        percent = 0;
    if (percent > 100)
        percent = 100;
    return (int)(percent * 255.0f / 100.0f + 0.5f);
}

void motor_init(void)
{

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << M1_IN1_GPIO) | (1ULL << M1_IN2_GPIO) |
                        (1ULL << M2_IN3_GPIO) | (1ULL << M2_IN4_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&io_conf);
    gpio_set_level(M1_IN1_GPIO, 0);
    gpio_set_level(M1_IN2_GPIO, 0);
    gpio_set_level(M2_IN3_GPIO, 0);
    gpio_set_level(M2_IN4_GPIO, 0);

    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz = LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch_conf = {
        .speed_mode = LEDC_MODE,
        .timer_sel = LEDC_TIMER,
        .hpoint = 0,
        .flags.output_invert = 0};

    ch_conf.gpio_num = M1_IN1_GPIO;
    ch_conf.channel = CH_M1_FWD;
    ch_conf.duty = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M1_IN2_GPIO;
    ch_conf.channel = CH_M1_REV;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M2_IN3_GPIO;
    ch_conf.channel = CH_M2_FWD;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M2_IN4_GPIO;
    ch_conf.channel = CH_M2_REV;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    battery_adc_init();

    motor_set_speed(0, 0);
    ESP_LOGI(TAG, "Motor driver initialized");
}

void motor_set_speed(float left_percent, float right_percent)
{
    /* 死区补偿：先补偿，再做限幅和 PWM 输出 */
    left_percent  = apply_deadzone_compensation(left_percent);
    right_percent = apply_deadzone_compensation(right_percent);

    /* 左右通道输出微调，补偿 M1/M2 通道的输出差异 */
    left_percent  *= MOTOR_OUTPUT_TRIM_M1;
    right_percent *= MOTOR_OUTPUT_TRIM_M2;

    /* 电机最大输出限制（死区补偿后再限，防止补偿放大后超限） */
    if (left_percent >  MAX_MOTOR_OUTPUT_PERCENT) left_percent  =  MAX_MOTOR_OUTPUT_PERCENT;
    if (left_percent < -MAX_MOTOR_OUTPUT_PERCENT) left_percent  = -MAX_MOTOR_OUTPUT_PERCENT;
    if (right_percent >  MAX_MOTOR_OUTPUT_PERCENT) right_percent =  MAX_MOTOR_OUTPUT_PERCENT;
    if (right_percent < -MAX_MOTOR_OUTPUT_PERCENT) right_percent = -MAX_MOTOR_OUTPUT_PERCENT;

    // 限制范围
    if (left_percent > 100.0f)
        left_percent = 100.0f;
    if (left_percent < -100.0f)
        left_percent = -100.0f;
    if (right_percent > 100.0f)
        right_percent = 100.0f;
    if (right_percent < -100.0f)
        right_percent = -100.0f;

    right_percent=-right_percent; // 右电机方向反向
    int left_duty = percent_to_duty(fabsf(left_percent));
    int right_duty = percent_to_duty(fabsf(right_percent));

    // 左电机
    if (left_percent > 0)
    {
        ledc_set_duty(LEDC_MODE, CH_M1_FWD, left_duty);
        ledc_set_duty(LEDC_MODE, CH_M1_REV, 0);
    }
    else if (left_percent < 0)
    {
        ledc_set_duty(LEDC_MODE, CH_M1_FWD, 0);
        ledc_set_duty(LEDC_MODE, CH_M1_REV, left_duty);
    }
    else
    {
        ledc_set_duty(LEDC_MODE, CH_M1_FWD, 0);
        ledc_set_duty(LEDC_MODE, CH_M1_REV, 0);
    }
    ledc_update_duty(LEDC_MODE, CH_M1_FWD);
    ledc_update_duty(LEDC_MODE, CH_M1_REV);

    // 右电机
    if (right_percent > 0)
    {
        ledc_set_duty(LEDC_MODE, CH_M2_FWD, right_duty);
        ledc_set_duty(LEDC_MODE, CH_M2_REV, 0);
    }
    else if (right_percent < 0)
    {
        ledc_set_duty(LEDC_MODE, CH_M2_FWD, 0);
        ledc_set_duty(LEDC_MODE, CH_M2_REV, right_duty);
    }
    else
    {
        ledc_set_duty(LEDC_MODE, CH_M2_FWD, 0);
        ledc_set_duty(LEDC_MODE, CH_M2_REV, 0);
    }
    ledc_update_duty(LEDC_MODE, CH_M2_FWD);
    ledc_update_duty(LEDC_MODE, CH_M2_REV);
}
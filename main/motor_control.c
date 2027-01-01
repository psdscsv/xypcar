// motor_control.c
// DRV8871 双路驱动 + 电池电压采样。
//
// DRV8871 真值表（每路）：
//   IN1=0, IN2=0 -> coast（高阻）
//   IN1=1, IN2=0 -> OUT1 高 / OUT2 低
//   IN1=0, IN2=1 -> OUT1 低 / OUT2 高
//   IN1=1, IN2=1 -> brake（慢衰减刹车）
// 这里用 sign-magnitude：一路 PWM、另一路恒低；PWM 关闭期间为 coast。
// 20kHz 高于可听范围，10bit 分辨率（0.1%）。
#include "motor_control.h"
#include "control_config.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "MOTOR";

/* ============ 电机引脚（沿用新 PCB：每路一片 DRV8871） ============ */
#define M1_IN1_GPIO 4   // 左电机
#define M1_IN2_GPIO 5
#define M2_IN1_GPIO 6   // 右电机
#define M2_IN2_GPIO 7

/* ============ 12V 电压检测 ============ */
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

/* ============ LEDC ============ */
#define LEDC_TIMER           LEDC_TIMER_0
#define LEDC_MODE            LEDC_LOW_SPEED_MODE
#define LEDC_FREQ_HZ         20000
#define LEDC_DUTY_RES        LEDC_TIMER_10_BIT
#define LEDC_DUTY_MAX        1023
#define CH_M1_FWD            LEDC_CHANNEL_0
#define CH_M1_REV            LEDC_CHANNEL_1
#define CH_M2_FWD            LEDC_CHANNEL_2
#define CH_M2_REV            LEDC_CHANNEL_3

static adc_oneshot_unit_handle_t s_adc_handle  = NULL;
static adc_cali_handle_t         s_cali_handle = NULL;
static bool                      s_cali_ready  = false;

/* 缓存的电池电压：只有控制任务会刷新，其他任务只读。 */
static float s_vbat = MOTOR_NOMINAL_VBAT;
static bool  s_vbat_valid = false;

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

/* 返回一次电池电压测量值；失败返回 -1。 */
static float battery_measure(void)
{
    if (s_adc_handle == NULL) return -1.0f;

    int sum_mv = 0;
    int valid  = 0;
    for (int i = 0; i < VBAT_AVG_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, VBAT_ADC_CHANNEL, &raw) != ESP_OK) {
            continue;
        }
        int mv = 0;
        if (s_cali_ready) {
            if (adc_cali_raw_to_voltage(s_cali_handle, raw, &mv) != ESP_OK) continue;
        } else {
            mv = (int)((float)raw * 3300.0f / 4095.0f + 0.5f);
        }
        sum_mv += mv;
        valid++;
    }
    if (valid == 0) return -1.0f;
    return ((float)sum_mv / (float)valid) / 1000.0f * VBAT_DIV_RATIO;
}

float motor_update_supply_voltage(void)
{
    float v = battery_measure();
    if (v > MOTOR_MIN_TRUSTED_VBAT && v < MOTOR_MAX_TRUSTED_VBAT) {
        if (!s_vbat_valid) {
            s_vbat = v;
            s_vbat_valid = true;
        } else {
            s_vbat += 0.25f * (v - s_vbat);
        }
    } else if (v > 0.0f) {
        ESP_LOGW(TAG, "Battery voltage reading out of range: %.2f V", v);
    }
    return s_vbat;
}

float motor_read_supply_voltage(void)
{
    return s_vbat;
}

float motor_max_voltage(void)
{
    float vbat = s_vbat_valid ? s_vbat : MOTOR_NOMINAL_VBAT;
    return vbat * MOTOR_MAX_DUTY_FRACTION;
}

static int volts_to_duty(float volts, float vbat)
{
    float duty = fabsf(volts) / vbat * (float)LEDC_DUTY_MAX;
    if (duty < 0.0f) duty = 0.0f;
    if (duty > (float)LEDC_DUTY_MAX) duty = (float)LEDC_DUTY_MAX;
    return (int)(duty + 0.5f);
}

static void set_hbridge(int fwd_ch, int rev_ch, float volts, float vbat)
{
    int duty = (volts == 0.0f) ? 0 : volts_to_duty(volts, vbat);
    if (volts > 0.0f) {
        ledc_set_duty(LEDC_MODE, fwd_ch, duty);
        ledc_set_duty(LEDC_MODE, rev_ch, 0);
    } else if (volts < 0.0f) {
        ledc_set_duty(LEDC_MODE, fwd_ch, 0);
        ledc_set_duty(LEDC_MODE, rev_ch, duty);
    } else {
        ledc_set_duty(LEDC_MODE, fwd_ch, 0);
        ledc_set_duty(LEDC_MODE, rev_ch, 0);
    }
    ledc_update_duty(LEDC_MODE, fwd_ch);
    ledc_update_duty(LEDC_MODE, rev_ch);
}

void motor_coast(void)
{
    ledc_set_duty(LEDC_MODE, CH_M1_FWD, 0);
    ledc_set_duty(LEDC_MODE, CH_M1_REV, 0);
    ledc_set_duty(LEDC_MODE, CH_M2_FWD, 0);
    ledc_set_duty(LEDC_MODE, CH_M2_REV, 0);
    ledc_update_duty(LEDC_MODE, CH_M1_FWD);
    ledc_update_duty(LEDC_MODE, CH_M1_REV);
    ledc_update_duty(LEDC_MODE, CH_M2_FWD);
    ledc_update_duty(LEDC_MODE, CH_M2_REV);
}

void motor_set_voltage(float left_volts, float right_volts)
{
    float vbat = s_vbat_valid ? s_vbat : MOTOR_NOMINAL_VBAT;
    float vmax = vbat * MOTOR_MAX_DUTY_FRACTION;

    if (!isfinite(left_volts))  left_volts  = 0.0f;
    if (!isfinite(right_volts)) right_volts = 0.0f;

    /* 先按当前电池可输出的最大电压限幅，再做通道微调与方向处理。 */
    if (left_volts >  vmax) left_volts  =  vmax;
    if (left_volts < -vmax) left_volts  = -vmax;
    if (right_volts >  vmax) right_volts =  vmax;
    if (right_volts < -vmax) right_volts = -vmax;

    left_volts  *= MOTOR_LEFT_TRIM;
    right_volts *= MOTOR_RIGHT_TRIM;

#if MOTOR_LEFT_INVERT
    left_volts = -left_volts;
#endif
#if MOTOR_RIGHT_INVERT
    right_volts = -right_volts;
#endif

    set_hbridge(CH_M1_FWD, CH_M1_REV, left_volts, vbat);
    set_hbridge(CH_M2_FWD, CH_M2_REV, right_volts, vbat);
}

void motor_set_speed(float left_percent, float right_percent)
{
    float vbat = s_vbat_valid ? s_vbat : MOTOR_NOMINAL_VBAT;
    motor_set_voltage(left_percent  * 0.01f * vbat,
                      right_percent * 0.01f * vbat);
}

void motor_init(void)
{
    /* 先把四个输入脚拉低（coast），再交给 LEDC 接管。 */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << M1_IN1_GPIO) | (1ULL << M1_IN2_GPIO) |
                        (1ULL << M2_IN1_GPIO) | (1ULL << M2_IN2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    gpio_set_level(M1_IN1_GPIO, 0);
    gpio_set_level(M1_IN2_GPIO, 0);
    gpio_set_level(M2_IN1_GPIO, 0);
    gpio_set_level(M2_IN2_GPIO, 0);

    ledc_timer_config_t timer_conf = {
        .speed_mode      = LEDC_MODE,
        .timer_num       = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz         = LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch_conf = {
        .speed_mode      = LEDC_MODE,
        .timer_sel       = LEDC_TIMER,
        .hpoint          = 0,
        .duty            = 0,
        .intr_type       = LEDC_INTR_DISABLE,
        .flags.output_invert = 0,
    };

    ch_conf.gpio_num = M1_IN1_GPIO;
    ch_conf.channel  = CH_M1_FWD;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M1_IN2_GPIO;
    ch_conf.channel  = CH_M1_REV;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M2_IN1_GPIO;
    ch_conf.channel  = CH_M2_FWD;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    ch_conf.gpio_num = M2_IN2_GPIO;
    ch_conf.channel  = CH_M2_REV;
    ESP_ERROR_CHECK(ledc_channel_config(&ch_conf));

    battery_adc_init();
    motor_update_supply_voltage();

    motor_coast();
    ESP_LOGI(TAG, "DRV8871 x2 ready: PWM %d Hz, 10-bit, Vbat=%.2fV, invert L/R=%d/%d",
             LEDC_FREQ_HZ, s_vbat, MOTOR_LEFT_INVERT, MOTOR_RIGHT_INVERT);
}

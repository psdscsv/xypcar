// encoder.c
// 正交编码器计数 + 滑窗测速。
//
// 新电机 PPR=110，4 倍频后 440 脉冲/转，r=0.1m 时 1 个脉冲 ≈ 1.43mm。
// 20ms 单拍差分时 1 个脉冲 ≈ 0.071 m/s 的量化台阶，直接进速度环会抖。
// 这里用 40ms 滑窗（约 2 个控制拍）再叠加一阶低通，把量化噪声压下去。
#include "encoder.h"
#include "control_config.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "Encoder";

#define ENC_LEFT_A_GPIO   8
#define ENC_LEFT_B_GPIO   9
#define ENC_RIGHT_A_GPIO  10
#define ENC_RIGHT_B_GPIO  11

#define TWO_PI 6.283185307f

static volatile int s_left_pulse = 0;
static volatile int s_right_pulse = 0;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint8_t s_left_last_state = 0;
static volatile uint8_t s_right_last_state = 0;

static const int8_t s_quadrature_table[4][4] = {
    {0, 1, -1, 0},
    {-1, 0, 0, 1},
    {1, 0, 0, -1},
    {0, -1, 1, 0}
};

/* ---------------- 测速历史 ---------------- */
#define ENC_HIST_LEN 8
static int32_t s_hist_left[ENC_HIST_LEN];
static int32_t s_hist_right[ENC_HIST_LEN];
static int64_t s_hist_us[ENC_HIST_LEN];
static int     s_hist_head = 0;     // 下一个写入位置
static int     s_hist_count = 0;

static float s_speed_left = 0.0f;
static float s_speed_right = 0.0f;
static bool  s_speed_primed = false;

static void IRAM_ATTR encoder_isr(gpio_num_t gpio_a, gpio_num_t gpio_b,
                                  volatile int *pulse_counter, volatile uint8_t *last_state)
{
    uint8_t a = gpio_get_level(gpio_a);
    uint8_t b = gpio_get_level(gpio_b);
    uint8_t curr_state = (a << 1) | b;

    int8_t inc = s_quadrature_table[*last_state][curr_state];
    if (inc != 0) {
        portENTER_CRITICAL_ISR(&s_mux);
        *pulse_counter += inc;
        portEXIT_CRITICAL_ISR(&s_mux);
    }
    *last_state = curr_state;
}

static void IRAM_ATTR left_isr_handler(void *arg)
{
    encoder_isr(ENC_LEFT_A_GPIO, ENC_LEFT_B_GPIO, &s_left_pulse, &s_left_last_state);
}

static void IRAM_ATTR right_isr_handler(void *arg)
{
    encoder_isr(ENC_RIGHT_A_GPIO, ENC_RIGHT_B_GPIO, &s_right_pulse, &s_right_last_state);
}

bool encoder_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << ENC_LEFT_A_GPIO) | (1ULL << ENC_LEFT_B_GPIO) |
                        (1ULL << ENC_RIGHT_A_GPIO) | (1ULL << ENC_RIGHT_B_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    gpio_set_intr_type(ENC_LEFT_A_GPIO, GPIO_INTR_ANYEDGE);
    gpio_set_intr_type(ENC_LEFT_B_GPIO, GPIO_INTR_ANYEDGE);
    gpio_set_intr_type(ENC_RIGHT_A_GPIO, GPIO_INTR_ANYEDGE);
    gpio_set_intr_type(ENC_RIGHT_B_GPIO, GPIO_INTR_ANYEDGE);

    static bool isr_installed = false;
    if (!isr_installed) {
        ESP_ERROR_CHECK(gpio_install_isr_service(0));
        isr_installed = true;
    }

    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_LEFT_A_GPIO, left_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_LEFT_B_GPIO, left_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_RIGHT_A_GPIO, right_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_RIGHT_B_GPIO, right_isr_handler, NULL));

    s_left_last_state = (gpio_get_level(ENC_LEFT_A_GPIO) << 1) | gpio_get_level(ENC_LEFT_B_GPIO);
    s_right_last_state = (gpio_get_level(ENC_RIGHT_A_GPIO) << 1) | gpio_get_level(ENC_RIGHT_B_GPIO);

    /* 清空测速历史，之后由控制环周期调用 encoder_get_speed 建立基准。 */
    s_hist_head = 0;
    s_hist_count = 0;
    s_speed_left = 0.0f;
    s_speed_right = 0.0f;
    s_speed_primed = false;

    ESP_LOGI(TAG, "Encoder ready: 4x quadrature, PPR=%d, %d counts/rev, r=%.3fm",
             PPR_RAW, PPR_RAW * 4, (float)WHEEL_RADIUS);
    return true;
}

void encoder_get_pulse(int *left, int *right)
{
    int left_val, right_val;
    portENTER_CRITICAL(&s_mux);
    left_val = s_left_pulse;
    right_val = s_right_pulse;
    portEXIT_CRITICAL(&s_mux);

    /* 方向校正：右轮电机/编码器安装方向与左轮相反，沿用旧硬件的取反。 */
    left_val  *= ENCODER_LEFT_SIGN;
    right_val *= ENCODER_RIGHT_SIGN;

    if (left)  *left  = left_val;
    if (right) *right = right_val;
}

void encoder_get_distance(float *left_dist_m, float *right_dist_m)
{
    if (!left_dist_m || !right_dist_m) return;

    int left_pulse, right_pulse;
    encoder_get_pulse(&left_pulse, &right_pulse);

    const float dist_per_pulse = (TWO_PI * WHEEL_RADIUS) / (PPR_RAW * 4.0f);
    *left_dist_m  = (float)left_pulse  * dist_per_pulse;
    *right_dist_m = (float)right_pulse * dist_per_pulse;
}

void encoder_get_speed(float *left_speed_ms, float *right_speed_ms)
{
    if (!left_speed_ms || !right_speed_ms) return;

    int32_t left_cnt, right_cnt;
    int l, r;
    encoder_get_pulse(&l, &r);
    left_cnt = l;
    right_cnt = r;

    const int64_t now_us = esp_timer_get_time();
    const int64_t window_us = (int64_t)ENCODER_SPEED_WINDOW_MS * 1000LL;
    const float dist_per_pulse = (TWO_PI * WHEEL_RADIUS) / (PPR_RAW * 4.0f);

    if (s_hist_count > 0) {
        /* 从最新往旧找：第一个“至少一个窗口之前”的采样作为差分基准。 */
        int pick = (s_hist_head - s_hist_count + ENC_HIST_LEN) % ENC_HIST_LEN;
        for (int i = 0; i < s_hist_count; i++) {
            int idx = (s_hist_head - 1 - i + 2 * ENC_HIST_LEN) % ENC_HIST_LEN;
            if (now_us - s_hist_us[idx] >= window_us) {
                pick = idx;
                break;
            }
        }

        int64_t dt_us = now_us - s_hist_us[pick];
        if (dt_us >= 5000) {
            float dt = (float)dt_us * 1e-6f;
            float raw_l = (float)(left_cnt  - s_hist_left[pick])  * dist_per_pulse / dt;
            float raw_r = (float)(right_cnt - s_hist_right[pick]) * dist_per_pulse / dt;

            if (!s_speed_primed) {
                s_speed_left  = raw_l;
                s_speed_right = raw_r;
                s_speed_primed = true;
            } else {
                s_speed_left  += ENCODER_SPEED_LPF_ALPHA * (raw_l - s_speed_left);
                s_speed_right += ENCODER_SPEED_LPF_ALPHA * (raw_r - s_speed_right);
            }
        }
    }

    /* 记录当前采样，供后续窗口使用。 */
    s_hist_left[s_hist_head]  = left_cnt;
    s_hist_right[s_hist_head] = right_cnt;
    s_hist_us[s_hist_head]    = now_us;
    s_hist_head = (s_hist_head + 1) % ENC_HIST_LEN;
    if (s_hist_count < ENC_HIST_LEN) s_hist_count++;

    *left_speed_ms  = s_speed_left;
    *right_speed_ms = s_speed_right;
}

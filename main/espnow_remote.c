/*
 * ESP-NOW 遥控接收端（ESP32-S3 小车）
 *
 * 协议：espnow_msg_t (type=DATA) 的 payload 为 espnow_joy_cmd_t
 *       throttle/steer 为 -100~+100 归一化值，stop=1 表示急停。
 * 换算：target_speed = throttle/100 * REMOTE_MAX_SPEED_MS
 *       target_turn  = -(steer/100) * REMOTE_MAX_TURN_DPS
 *       （与现有 BLE 协议的符号约定一致：steer 正=右转）
 *
 * 掉线保护：超过 REMOTE_LINK_TIMEOUT_MS 没收到遥控包，且最后一次写入
 *           car_control 的来源仍是 ESP-NOW 时，自动置 stop=1 停车。
 *           如果期间 BLE/Web 接管了控制（source != ESPNOW），不再强行停车。
 */
#include "espnow_remote.h"
#include "espnow_common.h"
#include "espnow_joy.h"
#include "car_control.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static const char *TAG = "ESPNOW_REMOTE";

/* 摇杆满量程对应的物理控制量（与 BLE 协议默认标定一致，可按手感调整） */
#define REMOTE_MAX_SPEED_MS      1.0f    /* 100 -> 1.0 m/s */
#define REMOTE_MAX_TURN_DPS      100.0f  /* 100 -> 100 °/s */
#define REMOTE_LINK_TIMEOUT_MS   300     /* 遥控器 50Hz 发送，连续约 15 包丢失则停车 */
#define REMOTE_WATCHDOG_PERIOD_MS 50

static volatile uint32_t s_last_rx_ms   = 0;
static volatile bool     s_link_active = false;

/* 最近一次遥控器的急停锁存状态（供 BLE 遥测回传给 App）。 */
static volatile bool     s_stop_latched = false;
/* 遥控器 BOOT 键通过 reserved bit0 发送短脉冲；上升沿计数。
 * App 根据这个计数变化来启停模型导航。 */
static volatile uint32_t s_nav_event_count = 0;
static bool              s_nav_bit_initialized = false;
static bool              s_nav_bit_last = false;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* 给遥控器 (发送方) 添加对端，以便回 ACK */
static void add_peer_if_missing(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) return;

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;

    esp_err_t err = esp_now_add_peer(&peer);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "add remote peer failed: %s", esp_err_to_name(err));
    }
}

/* 校验并解析 espnow_msg_t：type=DATA，payload 为 espnow_joy_cmd_t */
static bool parse_joy_cmd(const uint8_t *data, int len,
                          espnow_joy_cmd_t *cmd, uint32_t *seq_out)
{
    const int hdr_len = (int)(sizeof(espnow_msg_type_t) + sizeof(uint32_t) + sizeof(uint16_t));
    if (data == NULL || len < hdr_len) return false;

    espnow_msg_type_t type;
    uint32_t seq;
    uint16_t payload_len;
    int off = 0;
    memcpy(&type, data + off, sizeof(type));        off += sizeof(type);
    memcpy(&seq,  data + off, sizeof(seq));         off += sizeof(seq);
    memcpy(&payload_len, data + off, sizeof(payload_len)); off += sizeof(payload_len);

    if (type != ESPNOW_MSG_TYPE_DATA) return false;
    if (payload_len != sizeof(espnow_joy_cmd_t)) return false;
    if (len < off + payload_len) return false;

    memcpy(cmd, data + off, sizeof(*cmd));
    *seq_out = seq;
    return true;
}

static void recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    if (recv_info == NULL) return;

    espnow_joy_cmd_t cmd;
    uint32_t seq = 0;
    if (!parse_joy_cmd(data, len, &cmd, &seq)) {
        return; /* 不是遥控数据包，忽略 */
    }

    const uint8_t *src = recv_info->src_addr;

    const bool remote_stop = cmd.stop != 0;
    s_stop_latched = remote_stop;

    const bool nav_bit = (cmd.reserved & 0x01U) != 0;
    if (!s_nav_bit_initialized) {
        s_nav_bit_initialized = true;
        s_nav_bit_last = nav_bit;
    } else {
        if (nav_bit && !s_nav_bit_last && !remote_stop) {
            s_nav_event_count++;
            ESP_LOGI(TAG, "Remote nav toggle event #%lu",
                     (unsigned long)s_nav_event_count);
        }
        s_nav_bit_last = nav_bit;
    }

    int16_t throttle = cmd.throttle;
    int16_t steer    = cmd.steer;

    car_control_params_t params = {
        .stop         = cmd.stop ? 1 : 0,
        .target_speed = (float)throttle / 100.0f * REMOTE_MAX_SPEED_MS,
        .target_turn  = -((float)steer / 100.0f * REMOTE_MAX_TURN_DPS),
        .pid_flag     = 0.0f,
        .pid_kp       = 0.0f,
        .pid_ki       = 0.0f,
        .pid_kd       = 0.0f,
        .source       = CAR_CTRL_SOURCE_ESPNOW,
    };

    bool was_active = s_link_active;
    s_last_rx_ms = now_ms();
    s_link_active = true;

    if (!was_active) {
        ESP_LOGI(TAG, "Remote %02X:%02X:%02X:%02X:%02X:%02X connected (seq=%lu)",
                 src[0], src[1], src[2], src[3], src[4], src[5], (unsigned long)seq);
    }

    car_control_update_params(&params);

    /* 回 ACK，让遥控器指示链路状态 */
    add_peer_if_missing(src);
    espnow_msg_t ack = {0};
    ack.type = ESPNOW_MSG_TYPE_ACK;
    ack.seq  = seq;
    ack.payload_len = 0;
    espnow_send(src, &ack);
}

static void link_watchdog_task(void *arg)
{
    (void)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(REMOTE_WATCHDOG_PERIOD_MS));

        if (!s_link_active) continue;
        if ((uint32_t)(now_ms() - s_last_rx_ms) <= REMOTE_LINK_TIMEOUT_MS) continue;

        s_link_active = false;

        car_control_params_t cur;
        car_control_get_params(&cur);
        if (cur.source == CAR_CTRL_SOURCE_ESPNOW) {
            car_control_params_t stop = {
                .stop         = 1,
                .target_speed = 0.0f,
                .target_turn  = 0.0f,
                .pid_flag     = 0.0f,
                .pid_kp       = 0.0f,
                .pid_ki       = 0.0f,
                .pid_kd       = 0.0f,
                .source       = CAR_CTRL_SOURCE_ESPNOW_TIMEOUT,
            };
            car_control_update_params(&stop);
            ESP_LOGW(TAG, "Remote link lost (>%d ms), stopping car", REMOTE_LINK_TIMEOUT_MS);
        } else {
            ESP_LOGI(TAG, "Remote link lost, control is held by another source");
        }
    }
}

void espnow_remote_init(void)
{
    ESP_ERROR_CHECK(espnow_common_init());

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    ESP_LOGI(TAG, "Local STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    ESP_ERROR_CHECK(esp_now_register_recv_cb(recv_cb));
    /* 遥控器默认广播发送，添加广播对端以便接收 */
    ESP_ERROR_CHECK(espnow_add_peer(ESPNOW_BROADCAST_MAC, true));

    xTaskCreate(link_watchdog_task, "espnow_wd", 3072, NULL, 4, NULL);

    ESP_LOGI(TAG, "ESP-NOW remote receiver ready on channel %d", ESPNOW_CHANNEL);
}

bool espnow_remote_stop_latched(void)
{
    return s_stop_latched;
}

uint32_t espnow_remote_nav_event_count(void)
{
    return s_nav_event_count;
}

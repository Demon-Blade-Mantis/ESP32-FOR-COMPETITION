/*
 * YD-ESP32-23 (ESP32-S3-N16R8) — BLE 控制板载 RGB (WS2812, GPIO48)
 *
 * 功能：
 *   1. 上电后 RGB 自动做 红 -> 蓝 -> 绿 的循环渐变（烧录完就能看到）
 *   2. BLE 广播设备名 "ESP32-S3-BLE"，Windows 蓝牙界面可直接发现/配对/连接
 *   3. 电脑通过 BLE 发一个数字：
 *        数字 % 3 == 1 -> 红色
 *        数字 % 3 == 2 -> 蓝色
 *        数字 % 3 == 0 -> 绿色
 *   4. 设置完成后通过 BLE notify 回中文："红色" / "蓝色" / "绿色"
 *   5. 手动设定的颜色保持 10 秒，之后自动恢复渐变；断开连接也恢复渐变
 *
 * 说明：ESP32-S3 仅支持 BLE，不支持经典蓝牙(SPP)，因此不会虚拟出 COM 口。
 *      电脑上用 tools/ble_console.py (bleak) 连接后即可收发文字。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_system.h"
#include "nvs_flash.h"

#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "YD-BLE";

/* ---------------- 可配置项 ---------------- */
#define DEVICE_NAME        "ESP32-S3-BLE"   /* Windows 蓝牙列表里显示的名字 */
#define RGB_GPIO           48               /* YD-ESP32-23 板载 WS2812 数据脚 */
#define SOLID_HOLD_MS      10000            /* 收到数字后纯色保持时间 */
/* ------------------------------------------ */

#define RGB_MUTEX_WAIT     pdMS_TO_TICKS(50)

/* RGB 工作状态 */
typedef enum {
    RGB_MODE_GRADIENT = 0,   /* 自动红->蓝->绿渐变 */
    RGB_MODE_SOLID          /* 手动指定纯色 */
} rgb_mode_t;

static rgb_mode_t rgb_mode = RGB_MODE_GRADIENT;
static uint8_t solid_r = 0, solid_g = 0, solid_b = 0;
static TickType_t solid_until = 0;
static SemaphoreHandle_t rgb_mutex;

/* RMT / WS2812 */
static rmt_channel_handle_t rgb_chan = NULL;
static rmt_encoder_handle_t rgb_encoder = NULL;
static rmt_transmit_config_t rgb_tx_cfg = { .loop_count = 0 };

/* BLE */
static uint8_t own_addr_type;
static uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t tx_val_handle = 0;

/* Nordic UART Service (128-bit)，与 tools/ble_console.py 保持一致 */
static const ble_uuid128_t nus_svc_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t nus_rx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
static const ble_uuid128_t nus_tx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);

/* =========================================================
 *  RGB (WS2812) 驱动
 * ========================================================= */

static void rgb_init(void)
{
    /*
     * 10 MHz 分辨率 => 1 tick = 100 ns
     * 标准 WS2812 时序（接近 datasheet 典型值）：
     *   0 码: 高 400ns / 低 800ns
     *   1 码: 高 800ns / 低 400ns
     * 一位 1.2us，周期约 833kHz，在 WS2812 允许范围内。
     */
    rmt_tx_channel_config_t chan_cfg = {
        .gpio_num = RGB_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
        .flags.invert_out = false,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&chan_cfg, &rgb_chan));

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 4, .level1 = 0, .duration1 = 8 },
        .bit1 = { .level0 = 1, .duration0 = 8, .level1 = 0, .duration1 = 4 },
        .flags.msb_first = 1,   /* WS2812 先送高位 */
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&enc_cfg, &rgb_encoder));
    ESP_ERROR_CHECK(rmt_enable(rgb_chan));
}

/* 真正往灯上写颜色（调用者必须已持有 rgb_mutex） */
static void rgb_set_raw(uint8_t r, uint8_t g, uint8_t b)
{
    /* WS2812 的颜色顺序是 GRB */
    uint8_t data[3] = { g, r, b };
    esp_err_t err = rmt_transmit(rgb_chan, rgb_encoder, data, sizeof(data), &rgb_tx_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt_transmit err=0x%x", err);
        return;
    }
    rmt_tx_wait_all_done(rgb_chan, 100);
}

/* 线性插值：红 -> 蓝 -> 绿 -> 红 */
static void gradient_color(int idx, uint8_t *r, uint8_t *g, uint8_t *b)
{
    const int steps = 150;              /* 每段 150 步 */
    int p = idx % (3 * steps);

    if (p < steps) {                    /* 红(255,0,0) -> 蓝(0,0,255) */
        *r = (uint8_t)(255 * (steps - p) / steps);
        *g = 0;
        *b = (uint8_t)(255 * p / steps);
    } else if (p < 2 * steps) {         /* 蓝 -> 绿(0,255,0) */
        int t = p - steps;
        *r = 0;
        *g = (uint8_t)(255 * t / steps);
        *b = (uint8_t)(255 * (steps - t) / steps);
    } else {                            /* 绿 -> 红 */
        int t = p - 2 * steps;
        *r = (uint8_t)(255 * t / steps);
        *g = (uint8_t)(255 * (steps - t) / steps);
        *b = 0;
    }
}

/*
 * RGB 任务：所有对 RMT 的写都集中在这里，避免和 BLE 回调抢外设。
 * 上电即开始渐变；收到数字后切纯色并保持，超时后自动回到渐变。
 */
static void rgb_task(void *arg)
{
    int idx = 0;
    TickType_t last_refresh = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(12));

        if (xSemaphoreTake(rgb_mutex, RGB_MUTEX_WAIT) != pdTRUE) {
            continue;
        }

        /* 有符号差值判断，tick 回绕也安全（FreeRTOS 推荐写法） */
        TickType_t now = xTaskGetTickCount();
        bool hold_solid = (rgb_mode == RGB_MODE_SOLID) &&
                          ((int32_t)(solid_until - now) > 0);

        if (hold_solid) {
            /* 纯色期间：隔一段时间重发一次，保证亮度稳定 */
            if ((TickType_t)(xTaskGetTickCount() - last_refresh) > pdMS_TO_TICKS(500)) {
                rgb_set_raw(solid_r, solid_g, solid_b);
                last_refresh = xTaskGetTickCount();
            }
        } else {
            /* 超时或断开 -> 回到渐变模式 */
            rgb_mode = RGB_MODE_GRADIENT;
            uint8_t r, g, b;
            gradient_color(idx++, &r, &g, &b);
            rgb_set_raw(r, g, b);
        }

        xSemaphoreGive(rgb_mutex);
    }
}

/* 供 BLE 回调调用：设置纯色并启动保持计时（内部加锁） */
static void rgb_set_solid(uint8_t r, uint8_t g, uint8_t b)
{
    if (xSemaphoreTake(rgb_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;
    }
    solid_r = r;
    solid_g = g;
    solid_b = b;
    rgb_mode = RGB_MODE_SOLID;
    solid_until = xTaskGetTickCount() + pdMS_TO_TICKS(SOLID_HOLD_MS);
    xSemaphoreGive(rgb_mutex);
}

/* 断开连接 -> 恢复渐变 */
static void rgb_back_to_gradient(void)
{
    if (xSemaphoreTake(rgb_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;
    }
    rgb_mode = RGB_MODE_GRADIENT;
    xSemaphoreGive(rgb_mutex);
}

/* =========================================================
 *  BLE 收发
 * ========================================================= */

static void start_advertising(void);

/* 通过 TX 特征 notify 一段文本给电脑 */
static void ble_send(uint16_t conn, const char *text)
{
    if (conn == BLE_HS_CONN_HANDLE_NONE || text == NULL || text[0] == '\0') {
        return;
    }
    if (tx_val_handle == 0) {
        return;
    }

    size_t len = strlen(text);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(text, (uint16_t)len);
    if (om == NULL) {
        ESP_LOGW(TAG, "mbuf 分配失败");
        return;
    }

    int rc = ble_gatts_notify_custom(conn, tx_val_handle, om);
    if (rc != 0) {
        /* notify 失败时 om 未被引擎接管，需要释放 */
        os_mbuf_free_chain(om);
        ESP_LOGW(TAG, "notify 失败 rc=%d（电脑端可能未订阅通知）", rc);
    }
}

/* RX 特征：收到电脑发来的数据 */
static int rx_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0) {
        return 0;
    }

    char buf[64];
    if (len > sizeof(buf) - 1) {
        len = sizeof(buf) - 1;
    }
    ble_hs_mbuf_to_flat(ctxt->om, buf, len, NULL);
    buf[len] = '\0';
    ESP_LOGI(TAG, "收到 %u 字节: %s", len, buf);

    /* 严格解析一个整数（允许前后空白） */
    char *end = NULL;
    long value = strtol(buf, &end, 10);
    bool ok = (end != buf);
    while (ok && (*end == ' ' || *end == '\r' || *end == '\n' || *end == '\t')) {
        end++;
    }
    if (ok && *end != '\0') {
        ok = false;
    }

    char reply[64];
    if (ok) {
        long rem = value % 3;
        if (rem < 0) {
            rem += 3;                    /* 兼容负数 */
        }

        uint8_t r, g, b;
        const char *color_name;
        if (rem == 1) {
            r = 255; g = 0;   b = 0;     color_name = "红色";
        } else if (rem == 2) {
            r = 0;   g = 0;   b = 255;   color_name = "蓝色";
        } else {
            r = 0;   g = 255; b = 0;     color_name = "绿色";
        }

        rgb_set_solid(r, g, b);
        snprintf(reply, sizeof(reply), "%s\r\n", color_name);
        ESP_LOGI(TAG, "%ld %% 3 = %ld -> %s", value, rem, color_name);
    } else {
        snprintf(reply, sizeof(reply), "请发送数字\r\n");
    }

    ble_send(conn, reply);
    return 0;
}

/* TX 特征（只用于 notify，读访问直接返回空） */
static int tx_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &nus_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &nus_rx_uuid.u,
                .access_cb = rx_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &nus_tx_uuid.u,
                .access_cb = tx_access,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &tx_val_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "BLE 已连接 conn=%d", conn_handle);
        } else {
            ESP_LOGW(TAG, "连接失败 status=%d", event->connect.status);
        }
        /* 仍继续广播，方便断开后重连 */
        start_advertising();
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "BLE 断开 reason=%d", event->disconnect.reason);
        conn_handle = BLE_HS_CONN_HANDLE_NONE;
        rgb_back_to_gradient();
        start_advertising();
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        start_advertising();
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "订阅变化 attr=%d notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        if (event->subscribe.cur_notify) {
            ble_send(event->subscribe.conn_handle, "BLE 已连接，发送数字控制 RGB\r\n");
        }
        break;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU=%d", event->mtu.value);
        break;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    default:
        break;
    }
    return 0;
}

static void start_advertising(void)
{
    /* 关键：设备名放进广播主数据，Windows 才能直接在列表里显示名字 */
    struct ble_hs_adv_fields adv_fields = { 0 };
    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv_fields.name = (const uint8_t *)DEVICE_NAME;
    adv_fields.name_len = strlen(DEVICE_NAME);
    adv_fields.name_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "设置广播数据失败 rc=%d", rc);
        return;
    }

    /* UUID 放扫描响应，避免主广播包超过 31 字节 */
    struct ble_hs_adv_fields rsp_fields = { 0 };
    rsp_fields.uuids128 = &nus_svc_uuid;
    rsp_fields.num_uuids128 = 1;
    rsp_fields.uuids128_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "设置扫描响应失败 rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params params = { 0 };
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    params.itvl_min = BLE_GAP_ADV_ITVL_MS(100);
    params.itvl_max = BLE_GAP_ADV_ITVL_MS(150);
    params.channel_map = 7;

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "广播中，设备名: %s", DEVICE_NAME);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "启动广播失败 rc=%d", rc);
    }
}

static void on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "地址类型推断失败 rc=%d", rc);
        return;
    }
    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE 协议栈复位 reason=%d", reason);
}

static void host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* 只做广播自恢复；不再强制断开连接（用户要手动保持连接） */
static void ble_watchdog_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        if (conn_handle == BLE_HS_CONN_HANDLE_NONE && !ble_gap_adv_active()) {
            ESP_LOGW(TAG, "广播停止，自动恢复");
            start_advertising();
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    rgb_mutex = xSemaphoreCreateMutex();
    rgb_init();

    /* 上电即从渐变开始（烧录完就能看到红->蓝->绿轮换） */
    xTaskCreate(rgb_task, "rgb_task", 3072, NULL, 3, NULL);

    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(gatt_svcs));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(gatt_svcs));
    ble_svc_gap_device_name_set(DEVICE_NAME);

    nimble_port_freertos_init(host_task);
    xTaskCreate(ble_watchdog_task, "ble_watch", 3072, NULL, 3, NULL);

    ESP_LOGI(TAG, "启动完成：%s，RGB 自动渐变中", DEVICE_NAME);
}

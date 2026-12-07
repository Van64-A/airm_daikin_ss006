/**
 * @file app_main.c
 * @brief 大金 BRY88AA151K → 树色空气检测仪（shuse.airm.ss006 / PID 0x6651）
 *
 * 合并工程：miot-t3pro（大金经典 ESP32 骨架 + 板载传感器驱动）
 *          × miot-ble-sdk/esp32/airm_adv（树色档案 / eid / 气体长连发）
 *
 * 数据流：板载传感器 → 换算（air_convert）→ MiBeacon V5 加密广播 → 米家蓝牙网关 → 云端
 *   HDC1080      → 温度 3.1001 (0x4C01 f32) / 湿度 3.1008 (0x4C08 f32)
 *   CM1106       → CO2  3.1029 (0x4C1D u16, 0~8000ppm)
 *   PM2005/2105  → 国标 AQI → 3.1028 (0x4C1C u16, 0~600)   ★树色无 PM2.5 槽位
 *   TGS2602      → µg/m³ ÷1000 夹取[0,2] → TVOC 3.1031 (0x4C1F f32)
 *   甲醛 3.1030  → AA 版无甲醛传感器，默认不上报（串口 hcho 可手动演示）
 *
 * ★气体硬规则（上游 2026-11-20 真机实测）：
 *   - TVOC/HCHO 值必须 ∈[0,2]，超范围云端 -704220043 打坏读口
 *   - 气体属性落库延迟 2~3 分钟：180 帧 ×400ms 长连发 + 45s 间隔补发 5 轮
 *   - 双槽顺序排队不打断（本固件只有 TVOC 一个气体槽）
 *
 * ★按键：AA 板 RESET 键在 GPIO19（yaml binary_sensor id:RESET pin:19），
 *   低有效 + 内部上拉。GPIO34 是 TGS2602 纯模拟输出，绝不参与按键判定
 *   （曾因预热电压误判「按住」，每 40ms 重启广播导致米家永远收不到数据）。
 *   短按(≥150ms) = 开 120s 配对唤醒窗口；长按 5s = 恢复出厂。
 *   一次按下只触发一次广播刷新（下降沿），按住期间不重复打断广播。
 *
 * 串口命令（115200 UART0）：
 *   info / factory / fire 0-5 / temp x / hum x / aqi n / co2 n / tvoc x / hcho x
 *   sim 0|1  —— 1=忽略板载传感器，用串口值调试（默认 0）
 */
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "miot_ble/miot_auth.h"
#include "miot_ble/miot_device.h"
#include "miot_ble/miot_beacon.h"

#include "gatt_miot.h"
#include "sensors.h"
#include "air_convert.h"

void miot_port_esp32_crypto_init(void);

static const char *TAG = "DAIKIN_AIRM";

/* ★★★ 改参数只动这一块 ★★★ */
#define AIRM_PID         0x6651          /* 树色空气检测仪（BLE）pdid 26193 */
#define AIRM_NAME        "SS006"         /* 扫描响应名字（与上游 airm_adv 一致） */

#define NVS_NS          "daikin_airm"    /* ★独立命名空间，勿与 t3pro/airm 混用 */
#define NVS_KEY_ID      "ident"
#define NVS_KEY_FCNT    "fcnt"

#define SW1_PIN         19               /* ★AA 板 RESET 面板键（低有效，内部上拉） */
#define ADV_PERIOD_MS   4000
#define EVENT_GAP_MS    400
#define EVENT_REPEAT    3
#define EVENT_REPEAT_GAS 180             /* 气体长连发 ~72s */
#define GAS_REFIRE_MAX   5
#define GAS_REFIRE_MS    45000
#define WAKE_WINDOW_MS  120000
#define ADV_CONN_ALWAYS 1
#define SENSOR_POLL_MS  10000

/* 槽位编号与上游 airm_adv 保持一致：0温 1湿 2AQI 3TVOC 4CO2 5甲醛 */
#define SLOT_TEMP 0
#define SLOT_HUM  1
#define SLOT_AQI  2
#define SLOT_TVOC 3
#define SLOT_CO2  4
#define SLOT_HCHO 5

/* eid = 0x4000 | (siid<<10) | (piid-1000)，siid=3 */
#define MB_OBJ_TEMP  0x4C01
#define MB_OBJ_HUM   0x4C08
#define MB_OBJ_AQI   0x4C1C
#define MB_OBJ_TVOC  0x4C1F
#define MB_OBJ_CO2   0x4C1D
#define MB_OBJ_HCHO  0x4C1E

/* AA 版无甲醛传感器：0=甲醛槽跳过（默认）；1=上报串口/固定值（仅演示） */
#define REPORT_HCHO 0

#if REPORT_HCHO
#define AIRM_SLOTS 6
#else
#define AIRM_SLOTS 5
#endif

static uint32_t s_fcnt;
static float    v_temp = 25.0f;          /* ℃   */
static float    v_hum  = 55.0f;          /* %   */
static uint16_t v_aqi  = 0;              /* 0~600 */
static float    v_tvoc = 0.0f;           /* mg/m³ [0,2] */
static uint16_t v_co2  = 550;            /* ppm（CM1106 预热期 550） */
static float    v_hcho = 0.0f;           /* mg/m³ [0,2]，AA 版默认不上报 */
static uint16_t v_pm25_raw;              /* 原始 PM2.5 µg/m³（仅日志） */
static float    v_tvoc_raw;              /* 原始 TVOC µg/m³（仅日志） */
static int      s_sim_mode;              /* 1=串口值优先，忽略传感器 */

static uint8_t  s_ev_obj;
static int      s_ev_left;
static uint8_t  s_gas_mask;
static uint8_t  s_gas_want;
static int      s_gas_rounds;
static uint32_t s_gas_refire_at;
static uint32_t s_wake_until;
static uint32_t s_last_sensor;
static uint32_t s_last_tvoc_fire;        /* TVOC 周期性长连发节流 */
static uint16_t s_dirty_piid;

/* TVOC 变化超过该阈值(mg/m³)触发一次长连发；否则最长 10 分钟兜底补发一次 */
#define TVOC_FIRE_DELTA   0.05f
#define TVOC_FIRE_MAX_MS  600000

static miot_auth_t   s_auth;
static miot_device_t s_dev;
static miot_port_t   s_port;

static uint8_t  s_mac_air[6];
static uint8_t  s_frame[32];
static int      s_idx;
static uint8_t  s_flen;
static int      s_logged_in;
static int      s_was_bound;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static bool win_active(void)
{
    return s_wake_until && (int32_t)(s_wake_until - now_ms()) > 0;
}

static uint32_t port_time_now(void *user)
{
    (void)user;
    return now_ms();
}

static int gap_event_cb(struct ble_gap_event *event, void *arg);

/* ---------------- 身份持久化 ---------------- */
static void id_save(void *user, const miot_auth_identity_t *id)
{
    (void)user;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    esp_err_t err = nvs_set_blob(h, NVS_KEY_ID, id, sizeof(*id));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "identity saved (%s), did[0..3]=%02X %02X %02X %02X",
             err == ESP_OK ? "ok" : "FAIL", id->did[0], id->did[1], id->did[2], id->did[3]);
}

static bool id_load(void *user, miot_auth_identity_t *id)
{
    (void)user;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(*id);
    esp_err_t err = nvs_get_blob(h, NVS_KEY_ID, id, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(*id)) return false;
    ESP_LOGI(TAG, "identity loaded, did[0..3]=%02X %02X %02X %02X",
             id->did[0], id->did[1], id->did[2], id->did[3]);
    return true;
}

static void fcnt_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) { s_fcnt = 1; return; }
    uint32_t v = 0;
    if (nvs_get_u32(h, NVS_KEY_FCNT, &v) != ESP_OK) v = 1;
    nvs_close(h);
    s_fcnt = v;
}

static void fcnt_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u32(h, NVS_KEY_FCNT, s_fcnt);
    nvs_commit(h);
    nvs_close(h);
}

static void port_log(void *user, int level, const char *tag, const char *fmt, ...)
{
    (void)user;
    va_list ap;
    va_start(ap, fmt);
    char buf[192];
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (level == MIOT_LOG_ERROR)      ESP_LOGE(tag, "%s", buf);
    else if (level == MIOT_LOG_WARN)  ESP_LOGW(tag, "%s", buf);
    else                              ESP_LOGI(tag, "%s", buf);
}

static int port_random(void *user, uint8_t *out, size_t len)
{
    (void)user;
    esp_fill_random(out, len);
    return 0;
}

/* ---------------- GATT 属性表（手机直连 GET / properties_changed） ----------------
 * 与上游 airm_adv 相同的 6 属性；甲醛保留在表里（App GET 返回 0），
 * 但 beacon 默认不发甲醛槽。 */
static miot_prop_t s_props[] = {
    { 3, 1001, MIOT_TYPE_FLOAT, MIOT_PROP_R, 4, &v_temp, 0, 0,    NULL, "temperature" },
    { 3, 1008, MIOT_TYPE_FLOAT, MIOT_PROP_R, 4, &v_hum,  0, 0,    NULL, "humidity" },
    { 3, 1028, MIOT_TYPE_U16,   MIOT_PROP_R, 2, &v_aqi,  0, 600,  NULL, "aqi" },
    { 3, 1031, MIOT_TYPE_FLOAT, MIOT_PROP_R, 4, &v_tvoc, 0, 0,    NULL, "tvoc" },
    { 3, 1029, MIOT_TYPE_U16,   MIOT_PROP_R, 2, &v_co2,  0, 8000, NULL, "co2" },
    { 3, 1030, MIOT_TYPE_FLOAT, MIOT_PROP_R, 4, &v_hcho, 0, 0,    NULL, "hcho" },
};

static void push_all_props(void)
{
    if (!s_auth.logged_in || !gatt_miot_is_connected()) return;
    static miot_spec_value_t v[6];
    memset(v, 0, sizeof(v));
    v[0].siid=3; v[0].piid=1001; v[0].type=MIOT_TYPE_FLOAT; v[0].val.f=v_temp;
    v[1].siid=3; v[1].piid=1008; v[1].type=MIOT_TYPE_FLOAT; v[1].val.f=v_hum;
    v[2].siid=3; v[2].piid=1028; v[2].type=MIOT_TYPE_U16;   v[2].val.u16=v_aqi;
    v[3].siid=3; v[3].piid=1031; v[3].type=MIOT_TYPE_FLOAT; v[3].val.f=v_tvoc;
    v[4].siid=3; v[4].piid=1029; v[4].type=MIOT_TYPE_U16;   v[4].val.u16=v_co2;
    v[5].siid=3; v[5].piid=1030; v[5].type=MIOT_TYPE_FLOAT; v[5].val.f=v_hcho;
    miot_device_send_props_changed(&s_dev, v, 6);
}

static void push_one_prop(uint8_t siid, uint16_t piid)
{
    if (!s_auth.logged_in || !gatt_miot_is_connected()) return;
    static miot_spec_value_t v;
    memset(&v, 0, sizeof(v));
    v.siid=siid; v.piid=piid;
    if      (piid==1001) { v.type=MIOT_TYPE_FLOAT; v.val.f=v_temp; }
    else if (piid==1008) { v.type=MIOT_TYPE_FLOAT; v.val.f=v_hum; }
    else if (piid==1028) { v.type=MIOT_TYPE_U16;   v.val.u16=v_aqi; }
    else if (piid==1031) { v.type=MIOT_TYPE_FLOAT; v.val.f=v_tvoc; }
    else if (piid==1029) { v.type=MIOT_TYPE_U16;   v.val.u16=v_co2; }
    else                 { v.type=MIOT_TYPE_FLOAT; v.val.f=v_hcho; }
    miot_device_send_props_changed(&s_dev, &v, 1);
}

static const char *slot_name(uint8_t s)
{
    switch (s) {
    case SLOT_TEMP: return "temp";
    case SLOT_HUM:  return "hum";
    case SLOT_AQI:  return "aqi";
    case SLOT_TVOC: return "tvoc";
    case SLOT_CO2:  return "co2";
    default:        return "hcho";
    }
}

static size_t encode_slot(uint8_t *objs, uint8_t slot)
{
    switch (slot) {
    case SLOT_TEMP: return miot_beacon_obj_f32(objs, MB_OBJ_TEMP, v_temp);
    case SLOT_HUM:  return miot_beacon_obj_f32(objs, MB_OBJ_HUM,  v_hum);
    case SLOT_AQI:  return miot_beacon_obj_u16(objs, MB_OBJ_AQI,  v_aqi);
    case SLOT_TVOC: return miot_beacon_obj_f32(objs, MB_OBJ_TVOC, v_tvoc);
    case SLOT_CO2:  return miot_beacon_obj_u16(objs, MB_OBJ_CO2,  v_co2);
    default:        return miot_beacon_obj_f32(objs, MB_OBJ_HCHO, v_hcho);
    }
}

/* ---------------- 广播 ---------------- */
static int build_frame(int idx)
{
    miot_beacon_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.pid = AIRM_PID;
    memcpy(cfg.mac_air, s_mac_air, 6);

    /* 未绑定：身份心跳帧。FC bit9(solicited) 必须置 1，App 才会发起连接 */
    if (!s_auth.bound) {
        int fl = miot_beacon_frame_hello(&cfg, s_fcnt, 2, s_frame, sizeof(s_frame));
        if (fl < 0) { ESP_LOGE(TAG, "hello rc=%d", fl); return fl; }
        s_frame[1] = 0x2A;
        s_flen = (uint8_t)fl;
        return fl;
    }

    memcpy(cfg.beacon_key, s_auth.id.bind_key, 16);

    uint8_t objs[16];
    uint8_t slot = (s_ev_left > 0) ? s_ev_obj : (uint8_t)(idx % AIRM_SLOTS);
    size_t n = encode_slot(objs, slot);

    int fl = miot_beacon_frame_v5_nomac(&cfg, s_fcnt, objs, n, s_frame, sizeof(s_frame));
    if (fl < 0) {
        ESP_LOGE(TAG, "frame rc=%d (crypto backend?)", fl);
        return fl;
    }
    if (win_active()) s_frame[1] = 0x5B;
    s_flen = (uint8_t)fl;
    return fl;
}

static void adv_start(void)
{
    if (ble_gap_adv_active()) return;

    static const ble_uuid16_t uuid_fe95 = BLE_UUID16_INIT(0xFE95);

    uint8_t sd[32];
    int n = 0;
    sd[n++] = 0x95; sd[n++] = 0xFE;
    memcpy(sd + n, s_frame, s_flen);
    n += s_flen;

    struct ble_hs_adv_fields f;
    memset(&f, 0, sizeof(f));
    /* 必须带 0xFE95 UUID 列表：Android ScanFilter 按它过滤，缺了页面永远空 */
    f.uuids16 = &uuid_fe95;
    f.num_uuids16 = 1;
    f.uuids16_is_complete = 1;
    f.svc_data_uuid16 = sd;
    f.svc_data_uuid16_len = (uint8_t)n;
    int rc = ble_gap_adv_set_fields(&f);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields rc=%d (svc_data=%dB)", rc, n);
        return;
    }

    static uint8_t mfr[16];
    int m = 0;
    mfr[m++] = 0x8F; mfr[m++] = 0x03;
    mfr[m++] = 0x30;
    mfr[m++] = (uint8_t)(s_auth.bound ? 0x00 : 0x20);
    mfr[m++] = (uint8_t)(AIRM_PID & 0xFF);
    mfr[m++] = (uint8_t)(AIRM_PID >> 8);
    mfr[m++] = (uint8_t)s_fcnt;
    for (int i = 0; i < 6; i++) mfr[m++] = s_mac_air[i];
    mfr[m++] = 0x08;

    struct ble_hs_adv_fields rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.name = (const uint8_t *)AIRM_NAME;
    rsp.name_len = sizeof(AIRM_NAME) - 1;
    rsp.name_is_complete = 1;
    rsp.mfg_data = mfr;
    rsp.mfg_data_len = (uint8_t)m;
    if (ble_gap_adv_rsp_set_fields(&rsp) != 0) ESP_LOGW(TAG, "adv_rsp set failed");

    struct ble_gap_adv_params p;
    memset(&p, 0, sizeof(p));
#if ADV_CONN_ALWAYS
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
#else
    p.conn_mode = win_active() ? BLE_GAP_CONN_MODE_UND : BLE_GAP_CONN_MODE_NON;
#endif
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    if (win_active()) {
        p.itvl_min = 48;
        p.itvl_max = 80;
    } else {
        p.itvl_min = s_auth.bound ? 800 : 160;
        p.itvl_max = s_auth.bound ? 800 : 320;
    }

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &p,
                           gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "adv_start rc=%d", rc);
}

static void adv_refresh(void)
{
    if (gatt_miot_is_connected()) return;
    if (ble_gap_adv_active()) ble_gap_adv_stop();
    adv_start();
}

/* ---------------- GAP 事件 ---------------- */
static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            gatt_miot_on_connect(event->connect.conn_handle, BLE_ATT_MTU_DFLT);
            ble_gap_adv_stop();
            ESP_LOGI(TAG, "phone connected -> adv stopped");
        } else {
            ESP_LOGW(TAG, "connect failed status=%d", event->connect.status);
            adv_start();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        gatt_miot_on_disconnect();
        miot_auth_on_disconnect(&s_auth);
        miot_device_session_reset(&s_dev);
        s_logged_in = 0;
        if (s_dirty_piid) {
            uint16_t pid = s_dirty_piid;
            s_dirty_piid = 0;
            push_one_prop(3, pid);
        }
        if (s_auth.bound != s_was_bound) {
            s_was_bound = s_auth.bound;
            build_frame(s_idx);
        }
        adv_start();
        ESP_LOGI(TAG, "disconnected reason=0x%02x -> adv resumed", event->disconnect.reason);
        return 0;

    case BLE_GAP_EVENT_MTU:
        gatt_miot_on_mtu(event->mtu.value);
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        adv_start();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "subscribe attr=%u notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        return 0;

    default:
        return 0;
    }
}

/* ---------------- 事件帧触发（气体长连发机制，照搬上游 airm_adv） ---------------- */
static void fire_slot(uint8_t slot, const char *src)
{
    s_fcnt++;
    if (slot == SLOT_TVOC || slot == SLOT_HCHO) {
        /* 气体：顺序排队不打断——已在窗内只记 mask，当前槽跑满 180 帧后再发下一槽 */
        s_gas_mask |= (uint8_t)(1u << slot);
        s_gas_want |= (uint8_t)(1u << slot);
        s_gas_rounds = GAS_REFIRE_MAX;
        s_gas_refire_at = now_ms() + GAS_REFIRE_MS;
        if (s_ev_left > 0 && (s_ev_obj == SLOT_TVOC || s_ev_obj == SLOT_HCHO)) {
            ESP_LOGW(TAG, ">>> %s fire %s (queued mask=0x%02X)",
                     src, slot_name(slot), s_gas_mask);
        } else {
            s_ev_obj = slot;
            s_ev_left = EVENT_REPEAT_GAS;
            s_gas_mask &= (uint8_t)~(1u << slot);
            ESP_LOGW(TAG, ">>> %s fire %s (long burst want=0x%02X)",
                     src, slot_name(slot), s_gas_want);
        }
    } else {
        s_ev_obj = slot;
        s_ev_left = EVENT_REPEAT;
        ESP_LOGI(TAG, ">>> %s fire %s", src, slot_name(slot));
    }
    {
        static const uint16_t pids[6] = {1001,1008,1028,1031,1029,1030};
        s_dirty_piid = pids[slot % 6];
        push_one_prop(3, s_dirty_piid);
    }
    build_frame(s_idx);
    adv_refresh();
}

/* ---------------- 板载传感器轮询 ---------------- */
static void sensor_tick(void)
{
    int16_t t;
    uint8_t h;
    uint16_t c, pm;
    float tvoc_ug;
    int mask = daikin_sensors_read(&t, &h, &c, &pm, &tvoc_ug);

    if (s_sim_mode) {
        ESP_LOGI(TAG, "sensor(sim): mask=0x%02X raw pm=%u tvoc=%.0fug (values kept)",
                 mask, pm, (double)tvoc_ug);
        return;
    }

    if (mask & DAIKIN_SENS_TH) {
        v_temp = air_clamp_temp((float)t / 10.0f);
        v_hum  = air_clamp_hum((float)h);
    }
    if (mask & DAIKIN_SENS_CO2) {
        v_co2 = air_clamp_co2(c);
    }
    if (mask & DAIKIN_SENS_PM) {
        v_pm25_raw = pm;
        v_aqi = air_clamp_aqi(air_pm25_to_aqi((float)pm));
    }
    if (mask & DAIKIN_SENS_TVOC) {
        v_tvoc_raw = tvoc_ug;
        float mg = air_tvoc_ug_to_mg(tvoc_ug);
        float delta = mg - v_tvoc;
        if (delta < 0) delta = -delta;
        v_tvoc = mg;
        /* 气体落库要长连发：变化超阈值 或 距上次连发超 10 分钟才触发，
         * 避免 10s 轮询把 72s 长连发窗口无限重置 */
        uint32_t now = now_ms();
        if (delta >= TVOC_FIRE_DELTA ||
            (int32_t)(now - s_last_tvoc_fire) >= TVOC_FIRE_MAX_MS) {
            s_last_tvoc_fire = now;
            fire_slot(SLOT_TVOC, "tvoc-change");
        }
    }

    if (mask) {
        ESP_LOGI(TAG, "sensor: %.1fC %.0f%% CO2=%uppm PM2.5=%uug AQI=%u TVOC=%.0fug(%.2fmg) mask=0x%02X",
                 (double)v_temp, (double)v_hum, v_co2, v_pm25_raw, v_aqi,
                 (double)v_tvoc_raw, (double)v_tvoc, mask);
    } else {
        ESP_LOGW(TAG, "sensor: all failed this round");
    }
}

/* ---------------- RESET 面板键（GPIO19，低有效 + 内部上拉） ----------------
 * ★AA 板教训（2026-12-03 日志）：早先把 GPIO34（TGS2602 模拟输出）当按键，
 * 预热电压爬升穿过数字阈值后被长期读成「按住」，每 40ms 触发一次
 * adv_refresh() 重启广播 → 完整广播包发不出去 → 米家网关永远收不到数据；
 * 更早期还误判长按 5s 擦掉 NVS，丢失米家绑定身份。
 * 现在的设计：
 *   - 按键只读 GPIO19（真实 RESET 键），GPIO34 纯 ADC，两条通道彻底分离；
 *   - 严格边沿状态机：IDLE → 消抖确认 → PRESSED（只在此刻刷一次广播）
 *     → 等待释放 → IDLE。按住期间不再重复刷新广播；
 *   - 长按 5s 才恢复出厂，且必须在「确认按下」之后连续保持；
 *   - 上电 3s 静默 + 150ms 消抖；恢复出厂另有串口 factory 兜底。 */
#define BTN_DEBOUNCE_MS   150
#define BTN_BOOT_GRACE_MS 3000
#define BTN_LONG_MS       5000
#define BTN_ACTIVE_LEVEL  0                 /* 低有效：按下接地 */

static void btn_task(void *arg)
{
    (void)arg;
    enum { BTN_IDLE, BTN_PRESSED } st = BTN_IDLE;
    uint32_t t_edge = 0;                    /* 进入当前状态的原始边沿时刻 */
    uint32_t t_down = 0;                    /* 确认按下的时刻 */
    bool long_done = false;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(30));
        if (now_ms() < BTN_BOOT_GRACE_MS) continue;

        bool raw_down = (gpio_get_level(SW1_PIN) == BTN_ACTIVE_LEVEL);

        if (st == BTN_IDLE) {
            if (!raw_down) { t_edge = 0; continue; }
            if (t_edge == 0) { t_edge = now_ms(); continue; }
            if ((int32_t)(now_ms() - t_edge) < BTN_DEBOUNCE_MS) continue;

            /* 确认按下：只在这里刷一次广播 */
            st = BTN_PRESSED;
            t_down = t_edge;
            long_done = false;
            s_wake_until = now_ms() + WAKE_WINDOW_MS;
            ESP_LOGW(TAG, "RESET key down -> wake window %ds", WAKE_WINDOW_MS / 1000);
            build_frame(s_idx);
            adv_refresh();
        } else {                            /* BTN_PRESSED */
            if (raw_down) {
                if (!long_done &&
                    (int32_t)(now_ms() - t_down) >= BTN_LONG_MS) {
                    long_done = true;
                    ESP_LOGW(TAG, "RESET held %dms -> erase NVS (factory reset)",
                             BTN_LONG_MS);
                    nvs_flash_erase();
                    vTaskDelay(pdMS_TO_TICKS(200));
                    esp_restart();
                }
                continue;                   /* 按住期间不动广播 */
            }
            /* 释放消抖：连续 90ms 读到松开才回 IDLE */
            uint32_t rel = now_ms();
            bool bounced = false;
            for (int i = 0; i < 3; i++) {
                vTaskDelay(pdMS_TO_TICKS(30));
                if (gpio_get_level(SW1_PIN) == BTN_ACTIVE_LEVEL) { bounced = true; break; }
            }
            if (bounced) continue;
            ESP_LOGI(TAG, "RESET key up after %lums",
                     (unsigned long)(rel - t_down));
            st = BTN_IDLE;
            t_edge = 0;
        }
    }
}

/* ---------------- 串口调试 ---------------- */
static void cli_task(void *arg)
{
    (void)arg;
    char line[64];
    for (;;) {
        if (fgets(line, sizeof(line), stdin) == NULL) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        for (char *p = line; *p; p++) { if (*p == '\r' || *p == '\n') { *p = 0; break; } }

        if (!strncmp(line, "temp", 4)) {
            const char *a = line + 4; while (*a == ' ') a++;
            if (*a) { v_temp = air_clamp_temp((float)atof(a)); fire_slot(SLOT_TEMP, "cli"); }
        } else if (!strncmp(line, "hum", 3)) {
            const char *a = line + 3; while (*a == ' ') a++;
            if (*a) { v_hum = air_clamp_hum((float)atof(a)); fire_slot(SLOT_HUM, "cli"); }
        } else if (!strncmp(line, "aqi", 3)) {
            const char *a = line + 3; while (*a == ' ') a++;
            if (*a) { v_aqi = air_clamp_aqi((uint16_t)atoi(a)); fire_slot(SLOT_AQI, "cli"); }
        } else if (!strncmp(line, "tvoc", 4)) {
            const char *a = line + 4; while (*a == ' ') a++;
            /* ★串口 TVOC 单位 mg/m³，直接夹取 [0,2]，超范围会打坏云端读口 */
            if (*a) { v_tvoc = air_tvoc_ug_to_mg((float)atof(a) * 1000.0f);
                      fire_slot(SLOT_TVOC, "cli"); }
        } else if (!strncmp(line, "co2", 3)) {
            const char *a = line + 3; while (*a == ' ') a++;
            if (*a) { v_co2 = air_clamp_co2((uint16_t)atoi(a)); fire_slot(SLOT_CO2, "cli"); }
        } else if (!strncmp(line, "hcho", 4)) {
            const char *a = line + 4; while (*a == ' ') a++;
            if (*a) { float mg = (float)atof(a);
                      if (mg < 0) mg = 0;
                      if (mg > 2.0f) mg = 2.0f;
                      v_hcho = mg; fire_slot(SLOT_HCHO, "cli"); }
        } else if (!strncmp(line, "fire", 4)) {
            const char *a = line + 4; while (*a == ' ') a++;
            if (*a) { int s = atoi(a); if (s >= 0 && s <= 5) fire_slot((uint8_t)s, "cli"); }
        } else if (!strncmp(line, "sim", 3)) {
            const char *a = line + 3; while (*a == ' ') a++;
            s_sim_mode = *a ? atoi(a) : !s_sim_mode;
            ESP_LOGW(TAG, "sim mode = %d (%s)", s_sim_mode,
                     s_sim_mode ? "cli values kept" : "board sensors active");
        } else if (!strncmp(line, "info", 4)) {
            ESP_LOGI(TAG, "PID=0x%04X MAC %02X:%02X:%02X:%02X:%02X:%02X bound=%d sim=%d "
                     "T=%.1f H=%.1f AQI=%u TVOC=%.2f CO2=%u HCHO=%.2f PM2.5raw=%u",
                     AIRM_PID,
                     s_mac_air[5], s_mac_air[4], s_mac_air[3],
                     s_mac_air[2], s_mac_air[1], s_mac_air[0],
                     s_auth.bound, s_sim_mode,
                     (double)v_temp, (double)v_hum, v_aqi, (double)v_tvoc,
                     v_co2, (double)v_hcho, v_pm25_raw);
        } else if (!strncmp(line, "factory", 7)) {
            ESP_LOGW(TAG, "cli factory -> erase NVS & reboot");
            nvs_flash_erase(); vTaskDelay(pdMS_TO_TICKS(200)); esp_restart();
        }
    }
}

/* ---------------- 启动 ---------------- */
static void on_sync(void)
{
    uint8_t addr[6];
    if (ble_hs_util_ensure_addr(0) == 0 &&
        ble_hs_id_copy_addr(BLE_ADDR_PUBLIC, addr, NULL) == 0) {
        /* ★帧内 MAC 必须 LSB 序，否则网关拼 nonce 错、加密帧永远解不开 */
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_BT);
        for (int i = 0; i < 6; i++) s_mac_air[i] = mac[5 - i];
    }
    ESP_LOGI(TAG, "host synced, MAC %02X:%02X:%02X:%02X:%02X:%02X bound=%d",
             s_mac_air[5], s_mac_air[4], s_mac_air[3],
             s_mac_air[2], s_mac_air[1], s_mac_air[0], s_auth.bound);

    s_idx = 0;
    build_frame(s_idx);
    adv_start();
    gatt_miot_dump_handles();
    s_was_bound = s_auth.bound;
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    /* 位敲 I2C 每次 gpio_config 都会打 conflict 告警（与 ADC 通道预留有关，
     * 功能无碍）——在传感器初始化之前就压掉，避免开机扫描刷屏淹没有效日志 */
    esp_log_level_set("gpio", ESP_LOG_ERROR);

    /* RESET 键 GPIO19：输入 + 内部上拉，低有效（AA 板 yaml id:RESET pin:19） */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << SW1_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "RESET key on GPIO%d, idle level=%d (expect 1)",
             SW1_PIN, gpio_get_level(SW1_PIN));
    xTaskCreate(btn_task, "btn", 3072, NULL, 3, NULL);
    xTaskCreate(cli_task, "cli", 4096, NULL, 2, NULL);

    /* 板载传感器（HDC1080 + CM1106 + PM2005/2105 + TGS2602） */
    daikin_sensors_init();

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    for (int i = 0; i < 6; i++) s_mac_air[i] = mac[5 - i];

    miot_port_esp32_crypto_init();
    fcnt_load();

    ESP_LOGI(TAG, "===== Daikin -> Shuse air monitor (SS006 / 0x%04X) =====", AIRM_PID);
    ESP_LOGI(TAG, "Mi Home: + -> add device -> SS006 / air monitor -> bind");

    memset(&s_port, 0, sizeof(s_port));
    s_port.send_notify = gatt_miot_notify_spec;
    s_port.time_now    = port_time_now;
    s_port.random      = port_random;
    s_port.log         = port_log;

    miot_device_init(&s_dev, &s_port);
    miot_device_attach(&s_dev, s_props, sizeof(s_props)/sizeof(s_props[0]),
                       NULL, NULL, NULL);

    miot_auth_port_t ap;
    memset(&ap, 0, sizeof(ap));
    ap.notify_0010 = gatt_miot_notify_auth_0010;
    ap.notify_0019 = gatt_miot_notify_auth_0019;
    ap.save        = id_save;
    ap.load        = id_load;
    ap.random      = port_random;
    miot_auth_init(&s_auth, &ap);

    uint32_t t0 = now_ms();
    miot_auth_prepare(&s_auth);
    ESP_LOGI(TAG, "ECDH prepare %lums", (unsigned long)(now_ms() - t0));

    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed");
        return;
    }
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = NULL;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(AIRM_NAME);
    gatt_miot_register_svcs();
    gatt_miot_bind(&s_auth, &s_dev);
    ble_att_set_preferred_mtu(247);

    nimble_port_freertos_init(host_task);

    uint32_t last_adv = 0;

    for (;;) {
        uint32_t t = now_ms();
        miot_auth_poll(&s_auth, t);

        if (s_auth.logged_in && !s_logged_in) {
            s_logged_in = 1;
            miot_device_set_session_keys(&s_dev, miot_auth_session_keys(&s_auth));
            ESP_LOGI(TAG, "*** session established: spec channel ready ***");
            push_all_props();
            /* App 往往在 session 后 ~300ms 才 SUBSCRIBE，连推三拍防错过初值窗口 */
            vTaskDelay(pdMS_TO_TICKS(300));
            push_all_props();
            vTaskDelay(pdMS_TO_TICKS(700));
            push_all_props();
        }

        if (s_auth.bound != s_was_bound) {
            s_was_bound = s_auth.bound;
            ESP_LOGI(TAG, "*** bind state -> %d ***", s_was_bound);
            build_frame(s_idx);
            adv_refresh();
        }

        {
            static bool win_was;
            bool win_now = win_active();
            if (win_was && !win_now) {
                build_frame(s_idx);
                adv_refresh();
            }
            win_was = win_now;
        }

        /* 每 10s 轮询板载传感器（读失败保留旧值） */
        if (t - s_last_sensor >= SENSOR_POLL_MS) {
            s_last_sensor = t;
            sensor_tick();
        }

        /* 气体顺序补发：当前槽跑满后发 mask 里下一槽；本轮发完等 45s 再整轮 */
        if (s_ev_left == 0 && (s_gas_mask || s_gas_want) && s_gas_rounds > 0) {
            if (s_gas_mask) {
                int b = 0;
                while (b < 8 && !(s_gas_mask & (1u << b))) b++;
                if (b < 8) {
                    s_ev_obj = (uint8_t)b;
                    s_gas_mask &= (uint8_t)~(1u << b);
                    s_ev_left = EVENT_REPEAT_GAS;
                    s_fcnt++;
                    build_frame(s_idx);
                    adv_refresh();
                }
            } else if ((int32_t)(now_ms() - s_gas_refire_at) >= 0) {
                s_gas_mask = s_gas_want;
                s_gas_rounds--;
                s_gas_refire_at = now_ms() + GAS_REFIRE_MS;
                int b = 0;
                while (b < 8 && !(s_gas_mask & (1u << b))) b++;
                if (b < 8 && s_gas_rounds > 0) {
                    s_ev_obj = (uint8_t)b;
                    s_gas_mask &= (uint8_t)~(1u << b);
                    s_ev_left = EVENT_REPEAT_GAS;
                    s_fcnt++;
                    ESP_LOGI(TAG, "gas refire rounds_left=%d slot=%u",
                             s_gas_rounds, s_ev_obj);
                    build_frame(s_idx);
                    adv_refresh();
                } else if (s_gas_rounds <= 0) {
                    s_gas_mask = 0;
                    s_gas_want = 0;
                }
            }
        }

        if (!gatt_miot_is_connected()) {
            uint32_t period = s_ev_left > 0 ? EVENT_GAP_MS : ADV_PERIOD_MS;
            if (t - last_adv >= period) {
                last_adv = t;
                if (s_ev_left > 0) {
                    s_ev_left--;
                    s_fcnt++;
                } else {
                    s_idx = (s_idx + 1) % AIRM_SLOTS;
                    s_fcnt++;
                }
                if ((s_fcnt % 10) == 0) fcnt_save();
                if (build_frame(s_idx) >= 0) adv_refresh();
            }
        } else if (s_logged_in) {
            /* 手机直连时每 5s 推一次全量 spec（页面实时读数） */
            static uint32_t last_spec;
            if (t - last_spec >= 5000) {
                last_spec = t;
                push_all_props();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

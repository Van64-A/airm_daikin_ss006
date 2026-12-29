/**
 * @file sensors.c
 * @brief 大金 BRY88AB151K（AB 版）板载传感器驱动
 *
 * 本文件由 AA 版 airm_daikin/main/sensors.c 派生，按 AB 版硬件重排总线与外设：
 *
 *   th_bus   I2C 19/21  -> HDC1080 0x40（温湿度）+ SGP30 0x58（TVOC）
 *   pm25_bus I2C 23/22  -> PM2005 / PM2105 0x28（12 字节帧）
 *   UART1   17/16 9600  -> CM1106 CO2（查询帧 {0x11,0x01,0x01,CRC}，应答 8 字节）
 *   UART2   18/5  9600  -> Winsen ZE08-CH2O 甲醛（QA 模式，查询 9 字节，应答 9 字节）
 *
 * 与 AA 版的本质差异（勿把两版引脚混用）：
 *   - AA 版只有一条 I2C(23/22)，HDC1080 与 PM 同挂；AB 版是两条独立总线
 *   - AA 版 TVOC 是 TGS2602 模拟输出(ADC GPIO34)；AB 版是数字 SGP30(I2C 0x58)
 *   - AB 版 GPIO19 是 th_bus SDA，绝不能再配成按键上拉输入（AA 版 GPIO19 才是键）
 *   - AB 版 GPIO34 是 RESET 键（外部上拉），本文件完全不碰 GPIO34
 *
 * 位敲 I2C（bit-bang）说明：
 *   硬件 I2C 外设在当前板子上表现不可靠（AA 版实测全 timeout），故主路径用
 *   GPIO 开漏位敲；位敲原语全部按 (sda, scl) 参数化，两条总线各走各的引脚。
 *   读数据必须用读地址（R/W=1），写指针用写地址，否则设备 NACK。
 *
 * SGP30 TVOC 换算口径（复刻上游 ESPHome yaml）：
 *   yaml: tvoc = sgp30.tvoc(ppb) * tvocmultiply(默认 3)，封顶 tvocmax(默认 10000 ug/m3)
 *   本驱动: tvoc_ugm3 = ppb * 3.0，封顶 10000；上电后前 15s 为 SGP30 初始化期不出数。
 *
 * ZE08-CH2O 甲醛口径（复刻 header/ze08-ch2o.h）：
 *   QA 模式：先发 9 字节设模式帧，之后每次发 9 字节查询帧，读最多 32 字节应答帧。
 *   帧同步：在缓冲中按偏移回溯找 0xFF 帧头 + 命令字（0x86 / 0x17）+ 校验和，
 *           避免残留字节或多帧粘连造成错位；校验 = (~(buf[1..7] 之和) + 1) & 0xFF，存于 buf[8]。
 *   FF 86 问答应答：(buf[2]<<8|buf[3]) = ug/m3 字段，直接作为浓度值。
 *   FF 17 主动/兼容应答：buf[2]=0x04 表示单位 ppb，(buf[4]<<8|buf[5]) = ppb，
 *           按 1 ppm = 1.25 mg/m3 换算 => ug/m3 = ppb * 1.25，与 FF 86 统一口径。
 *   部分兼容版模块切 QA 后主动上传停止，但对查询帧仍回 FF 17 帧头，故两种帧都解析。
 *   模块不在场时 UART 无应答；本驱动在连续失败后把 TX/RX 对调再试一次（兼容接反）。
 */
#include "sensors.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DAIKIN_SENS";

/* ---- AB 版总线引脚（yaml: th_bus / pm25_bus） ---- */
#define TH_SDA          19
#define TH_SCL          21
#define PM_SDA          23
#define PM_SCL          22
#define HDC1080_ADDR    0x40
#define HDC1080_CONV_MS 20
#define SGP30_ADDR      0x58
#define PM_ADDR         0x28            /* PM2005 / PM2105 读帧地址 */
#define PM_FRAME_LEN    12

/* ---- UART ---- */
#define CM_UART         UART_NUM_1
#define CM_TX_PIN       17
#define CM_RX_PIN       16
#define CM_BAUD         9600
#define CM_RESP_TIMEOUT_MS 300

#define ZE_UART         UART_NUM_2
#define ZE_TX_PIN       18              /* yaml tx_pin:18 rx_pin:5 */
#define ZE_RX_PIN       5
#define ZE_BAUD         9600
#define ZE_RESP_TIMEOUT_MS 1000

/* ---- SGP30 ---- */
#define SGP_INIT_MS     10              /* iaq init 后等待 */
#define SGP_MEAS_MS     30              /* measure 命令后等待：typ 12ms / max 30ms */
#define SGP_WARMUP_S    15              /* 上电后 15s 内为初始化期，读数无效 */
#define SGP_MULT        3.0f            /* yaml tvocmultiply 默认值 */
#define SGP_MAX_UG      10000.0f        /* yaml tvocmax 默认值 */

/* 各外设状态 */
static int  s_th_sda = -1, s_th_scl = -1;    /* HDC1080 所在总线 */
static int  s_sgp_sda = -1, s_sgp_scl = -1;  /* SGP30 所在总线 */
static int  s_pm_sda = -1, s_pm_scl = -1;    /* PM 所在总线 */
static bool s_th_ok, s_sgp_ok, s_pm_ok, s_co2_ok, s_ze_ok;
static bool s_ze_swapped;                      /* ZE08 TX/RX 曾对调 */

static int  s_th_fail_streak;
static uint32_t s_sgp_ready_at;               /* SGP30 初始化期结束时刻 */
static uint16_t s_sgp_tvoc_ppb;               /* 最近一次 SGP30 TVOC 原始 ppb */
static uint16_t s_sgp_co2_ppm;                /* 最近一次 SGP30 CO2-equivalent ppm */
static uint8_t s_pm_last_status = 0xFF;
static int  s_ze_fail_streak;

/* ---------------- 位敲 I2C 原语（两条总线通用） ---------------- */
#define BB_HALF_US  5   /* ~100kHz：半周期 5us */

static void bb_delay(void)
{
    esp_rom_delay_us(BB_HALF_US);
}

/** 位敲探测一个 7-bit 地址；返回 0=ACK, 1=NACK, 2=总线异常 */
static int bb_probe(int sda, int scl, uint8_t addr7)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = false,
    };
    gpio_config(&io);
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    bb_delay();

    if (gpio_get_level(sda) == 0 || gpio_get_level(scl) == 0) {
        return 2;                       /* 空闲就低：总线被拉死 */
    }

    /* START */
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 0); bb_delay();

    uint8_t byte = (uint8_t)(addr7 << 1);          /* R/W=0 */
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(sda, (byte >> i) & 1);
        bb_delay();
        gpio_set_level(scl, 1); bb_delay();
        gpio_set_level(scl, 0); bb_delay();
    }

    /* 第 9 时钟读 ACK */
    gpio_set_level(sda, 1);
    bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    int ack = gpio_get_level(sda);      /* 0 = ACK */
    gpio_set_level(scl, 0); bb_delay();

    /* STOP */
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    gpio_set_level(sda, 1); bb_delay();

    return ack == 0 ? 0 : 1;
}

static const char *bb_str(int r)
{
    return r == 0 ? "ACK" : (r == 1 ? "NACK" : "BUS-STUCK");
}

/** 配置引脚为开漏并释放两线 */
static void bb_release(int sda, int scl)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = false,
    };
    gpio_config(&io);
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    bb_delay();
}

/** 发 START + addr+(R/W)，rw=0 写 / rw=1 读；成功返回 0，NACK 返回 1
 *  ★ACK 采样前多等一个半周期：SDA 从驱动低切到开漏释放后，靠上拉电阻充电需要建立时间。
 *    HDC1080 能容忍短建立时间，SGP30 不行（12-04 实测 SGP30 一直 NACK）。 */
static int bb_start_rw(int sda, int scl, uint8_t addr7, int rw)
{
    bb_release(sda, scl);
    gpio_set_level(sda, 0); bb_delay();          /* START */
    gpio_set_level(scl, 0); bb_delay();
    uint8_t byte = (uint8_t)((addr7 << 1) | (rw & 1));
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(sda, (byte >> i) & 1);
        bb_delay();
        gpio_set_level(scl, 1); bb_delay();
        gpio_set_level(scl, 0); bb_delay();
    }
    gpio_set_level(sda, 1); bb_delay(); bb_delay();   /* 释放 SDA，双倍建立时间 */
    gpio_set_level(scl, 1); bb_delay(); bb_delay();
    int ack = gpio_get_level(sda);
    gpio_set_level(scl, 0); bb_delay();
    return ack == 0 ? 0 : 1;
}

/** 读一字节并回 ACK(ack=1)/NACK(ack=0) */
static uint8_t bb_read_byte(int sda, int scl, int send_ack)
{
    uint8_t v = 0;
    gpio_set_level(sda, 1);                       /* 释放 SDA */
    for (int i = 0; i < 8; i++) {
        gpio_set_level(scl, 1); bb_delay();
        v = (uint8_t)((v << 1) | (gpio_get_level(sda) & 1));
        gpio_set_level(scl, 0); bb_delay();
    }
    gpio_set_level(sda, send_ack ? 0 : 1); bb_delay();  /* ACK 位 */
    gpio_set_level(scl, 1); bb_delay();
    gpio_set_level(scl, 0); bb_delay();
    gpio_set_level(sda, 1); bb_delay();
    return v;
}

/** 写一字节，返回 0=ACK */
static int bb_write_byte(int sda, int scl, uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(sda, (b >> i) & 1);
        bb_delay();
        gpio_set_level(scl, 1); bb_delay();
        gpio_set_level(scl, 0); bb_delay();
    }
    gpio_set_level(sda, 1); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    int ack = gpio_get_level(sda);
    gpio_set_level(scl, 0); bb_delay();
    return ack == 0 ? 0 : 1;
}

static void bb_stop(int sda, int scl)
{
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    gpio_set_level(sda, 1); bb_delay();
}

/* ---------------- 全地址位敲扫描 ---------------- */
static int bb_scan_full(int sda, int scl, const char *name)
{
    int found = 0;
    char list[96];
    size_t pos = 0;
    list[0] = '\0';
    bb_release(sda, scl);
    if (gpio_get_level(sda) == 0 || gpio_get_level(scl) == 0) {
        ESP_LOGE(TAG, "bb %s: BUS-STUCK (SDA=%d SCL=%d)", name,
                 gpio_get_level(sda), gpio_get_level(scl));
        return -1;
    }
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (bb_probe(sda, scl, (uint8_t)a) == 0) {
            found++;
            if (pos < sizeof(list) - 6) {
                pos += snprintf(list + pos, sizeof(list) - pos, " 0x%02X", a);
            }
        }
    }
    ESP_LOGI(TAG, "bb %s: %d dev%s", name, found, found ? list : " (none)");
    return found;
}

/* ---------------- HDC1080 温湿度（th_bus 0x40） ---------------- */
static bool bb_read_hdc1080(int sda, int scl, int16_t *temp_x10, uint8_t *hum_pct)
{
    if (bb_start_rw(sda, scl, HDC1080_ADDR, 0) != 0) {
        bb_stop(sda, scl);
        return false;
    }
    if (bb_write_byte(sda, scl, 0x00) != 0) {     /* 指向温度寄存器 */
        bb_stop(sda, scl);
        return false;
    }
    bb_stop(sda, scl);
    vTaskDelay(pdMS_TO_TICKS(HDC1080_CONV_MS));

    /* 读数据必须用读地址（R/W=1） */
    if (bb_start_rw(sda, scl, HDC1080_ADDR, 1) != 0) {
        bb_stop(sda, scl);
        return false;
    }
    uint8_t t_h = bb_read_byte(sda, scl, 1);
    uint8_t t_l = bb_read_byte(sda, scl, 1);
    uint8_t h_h = bb_read_byte(sda, scl, 1);
    uint8_t h_l = bb_read_byte(sda, scl, 0);       /* 最后 NACK */
    bb_stop(sda, scl);

    uint16_t t_raw = (uint16_t)((t_h << 8) | t_l);
    uint16_t h_raw = (uint16_t)((h_h << 8) | h_l);
    if (t_raw == 0x0000 || t_raw == 0xFFFF) return false;
    if (h_raw == 0xFFFF) return false;             /* 全 FF = 总线无人驱动 */
    float t = ((float)t_raw / 65536.0f) * 165.0f - 40.0f;
    float h = ((float)h_raw / 65536.0f) * 100.0f;
    if (t < -40.0f || t > 85.0f) return false;
    if (h < 0.0f) h = 0.0f;
    if (h > 100.0f) h = 100.0f;
    *temp_x10 = (int16_t)(t * 10.0f + (t >= 0 ? 0.5f : -0.5f));
    *hum_pct = (uint8_t)(h + 0.5f);
    return true;
}

static bool hdc1080_read(int16_t *temp_x10, uint8_t *hum_pct)
{
    if (s_th_sda < 0) return false;
    if (bb_read_hdc1080(s_th_sda, s_th_scl, temp_x10, hum_pct)) {
        s_th_fail_streak = 0;
        return true;
    }
    s_th_fail_streak++;
    if (s_th_fail_streak <= 3 || (s_th_fail_streak % 30) == 0) {
        ESP_LOGW(TAG, "hdc1080 fail#%d", s_th_fail_streak);
    }
    return false;
}

/* ---------------- SGP30 TVOC（th_bus 0x58） ----------------
 * 命令 0x2003 = Init Air Quality（上电一次），0x2008 = Measure Air Quality。
 * 应答：CO2eq_H CO2eq_L CRC TVOC_H TVOC_L CRC，CRC-8 (poly 0x31, init 0xFF)。 */
static uint8_t sgp_crc8(const uint8_t *d)
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/** 发 2 字节命令到 SGP30；成功返回 0 */
static int sgp_cmd(int sda, int scl, uint8_t hi, uint8_t lo)
{
    if (bb_start_rw(sda, scl, SGP30_ADDR, 0) != 0) { bb_stop(sda, scl); return 1; }
    if (bb_write_byte(sda, scl, hi) != 0)          { bb_stop(sda, scl); return 2; }
    if (bb_write_byte(sda, scl, lo) != 0)          { bb_stop(sda, scl); return 3; }
    bb_stop(sda, scl);
    return 0;
}

/** 读 SGP30 一轮：发 0x2008 → 等 12ms → 读 6 字节（含 CRC 校验）。
 *  stage 出参记录失败阶段：1=发命令无ACK 2=读START无ACK 3=CRC错 4=全FF 5=全00 */
static bool sgp_measure(int sda, int scl, uint16_t *tvoc_ppb, int *stage)
{
    *stage = 0;
    if (sgp_cmd(sda, scl, 0x20, 0x08) != 0) { *stage = 1; return false; }
    vTaskDelay(pdMS_TO_TICKS(SGP_MEAS_MS));   /* 数据手册：typ 12ms / max 30ms，取 max */

    if (bb_start_rw(sda, scl, SGP30_ADDR, 1) != 0) { bb_stop(sda, scl); *stage = 2; return false; }
    uint8_t buf[6];
    for (int i = 0; i < 6; i++) {
        buf[i] = bb_read_byte(sda, scl, i < 5);
    }
    bb_stop(sda, scl);

    bool all_ff = true, all_00 = true;
    for (int i = 0; i < 6; i++) {
        if (buf[i] != 0xFF) all_ff = false;
        if (buf[i] != 0x00) all_00 = false;
    }
    if (all_ff) { *stage = 4; return false; }
    if (all_00) { *stage = 5; return false; }
    if (sgp_crc8(buf) != buf[2])     { *stage = 3; return false; }
    if (sgp_crc8(buf + 3) != buf[5]) { *stage = 3; return false; }
    s_sgp_co2_ppm = (uint16_t)((buf[0] << 8) | buf[1]);   /* CO2-equivalent */
    *tvoc_ppb = (uint16_t)((buf[3] << 8) | buf[4]);
    return true;
}

static bool tvoc_read(float *tvoc_ugm3)
{
    if (!s_sgp_ok) return false;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if ((int32_t)(s_sgp_ready_at - now) > 0) return false;   /* 初始化期不出数 */

    static int s_sgp_fail;
    uint16_t ppb;
    int stage;
    if (!sgp_measure(s_sgp_sda, s_sgp_scl, &ppb, &stage)) {
        s_sgp_fail++;
        /* 前 3 次每次都打印，之后每 30 次（5 分钟）打一次，带原始字节便于定位 */
        if (s_sgp_fail <= 3 || (s_sgp_fail % 30) == 0) {
            uint8_t dbg[6] = {0};
            int st2 = 0;
            /* 再读一次拿原始字节（只用于打印） */
            if (sgp_cmd(s_sgp_sda, s_sgp_scl, 0x20, 0x08) == 0) {
                vTaskDelay(pdMS_TO_TICKS(12));
                if (bb_start_rw(s_sgp_sda, s_sgp_scl, SGP30_ADDR, 1) == 0) {
                    for (int i = 0; i < 6; i++) dbg[i] = bb_read_byte(s_sgp_sda, s_sgp_scl, i < 5);
                    bb_stop(s_sgp_sda, s_sgp_scl);
                    st2 = 100;
                } else { bb_stop(s_sgp_sda, s_sgp_scl); st2 = 200; }
            }
            ESP_LOGW(TAG, "sgp30 fail#%d stage=%d retry=%d raw=%02X %02X %02X %02X %02X %02X crc_calc=%02X/%02X",
                     s_sgp_fail, stage, st2,
                     dbg[0], dbg[1], dbg[2], dbg[3], dbg[4], dbg[5],
                     sgp_crc8(dbg), sgp_crc8(dbg + 3));
        }
        return false;
    }
    if (s_sgp_fail) {
        ESP_LOGI(TAG, "sgp30 recovered after %d fails, tvoc=%uppb", s_sgp_fail, ppb);
        s_sgp_fail = 0;
    }
    s_sgp_tvoc_ppb = ppb;
    float ug = (float)ppb * SGP_MULT;
    if (ug > SGP_MAX_UG) ug = SGP_MAX_UG;
    *tvoc_ugm3 = ug;
    return true;
}

uint16_t daikin_sensors_sgp_tvoc_ppb(void) { return s_sgp_tvoc_ppb; }
uint16_t daikin_sensors_sgp_co2_ppm(void)  { return s_sgp_co2_ppm; }

/* ---------------- PM2005 / PM2105 粉尘（pm25_bus 0x28） ----------------
 * 连读 12 字节帧：buf[0]=0x16 帧头、buf[2]=状态（0x80 完成 / 3 测量中 / 1 关闭 / 2 故障）、
 * PM2.5 = buf[5]<<8 | buf[6]。 */
static bool bb_read_pm(int sda, int scl, uint8_t *buf)
{
    if (bb_start_rw(sda, scl, PM_ADDR, 1) != 0) {
        bb_stop(sda, scl);
        return false;
    }
    for (int i = 0; i < PM_FRAME_LEN; i++) {
        buf[i] = bb_read_byte(sda, scl, i < PM_FRAME_LEN - 1);
    }
    bb_stop(sda, scl);
    return true;
}

static bool pm_read(uint16_t *pm25_ugm3)
{
    /* ★运行期自动重探：开机时 PM 不在（或后插的）每 30s 再探一次 0x28，
     *   找到就启用——用户可以热插拔 PM 传感器而不用重启（12-04 实测需求） */
    if (s_pm_sda < 0) {
        static uint32_t s_pm_last_probe;
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        if (s_pm_last_probe && (int32_t)(now - s_pm_last_probe) < 30000) return false;
        s_pm_last_probe = now;
        int r = bb_probe(PM_SDA, PM_SCL, PM_ADDR);
        ESP_LOGI(TAG, "pm re-probe 0x28@23/22 -> %s", bb_str(r));
        if (r != 0) return false;
        s_pm_sda = PM_SDA; s_pm_scl = PM_SCL;
        s_pm_ok = true;
        ESP_LOGI(TAG, "PM sensor attached at runtime -> enabled");
    }
    uint8_t buf[PM_FRAME_LEN];
    if (!bb_read_pm(s_pm_sda, s_pm_scl, buf)) return false;
    if (buf[0] != 0x16) return false;               /* 帧头不对 */

    if (buf[2] != s_pm_last_status) {
        s_pm_last_status = buf[2];
        const char *st = buf[2] == 0x80 ? "completed" :
                         buf[2] == 3    ? "detecting" :
                         buf[2] == 1    ? "closed"    :
                         buf[2] == 2    ? "malfunction" : "unknown";
        ESP_LOGI(TAG, "pm sensor status: 0x%02X (%s)", buf[2], st);
    }
    if (buf[2] == 1 || buf[2] == 2) return false;

    uint16_t v = (uint16_t)(((uint16_t)buf[5] << 8) | buf[6]);
    if (v > 1000) return false;                     /* 量程 0~1000 */
    *pm25_ugm3 = v;
    return true;
}

/* ---------------- CM1106 CO2（UART1） ---------------- */
static uint8_t cm_crc(const uint8_t *buf, int len)
{
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) sum = (uint8_t)(sum + buf[i]);
    return (uint8_t)(256 - sum);
}

static bool cm1106_read(uint16_t *co2_ppm)
{
    if (!s_co2_ok) return false;

    uint8_t cmd[4] = { 0x11, 0x01, 0x01, 0x00 };
    cmd[3] = cm_crc(cmd, 3);

    uart_flush_input(CM_UART);
    if (uart_write_bytes(CM_UART, cmd, 4) != 4) return false;

    uint8_t resp[8];
    int got = uart_read_bytes(CM_UART, resp, 8, pdMS_TO_TICKS(CM_RESP_TIMEOUT_MS));
    if (got != 8) return false;
    if (resp[0] != 0x16 || resp[1] != 0x05 || resp[2] != 0x01) return false;
    if (resp[7] != cm_crc(resp, 7)) return false;

    *co2_ppm = (uint16_t)(((uint16_t)resp[3] << 8) | resp[4]);
    return true;
}

/* ---------------- ZE08-CH2O 甲醛（UART2，兼容问答帧与主动上传帧） ----------------
 * 设 QA 模式：FF 01 78 41 00 00 00 00 46
 * 查询帧：  FF 01 86 00 00 00 00 00 79
 * 问答应答 9 字节：FF 86 [ugH ugL] [rsv][rsv] [ppbH ppbL] [rsv] chk
 * 主动上传 9 字节：FF 17 04 [dec] [ppbH ppbL] [fullH fullL] chk
 *   chk = (~(buf[1]+...+buf[7]) + 1) & 0xFF
 * 部分兼容版模块切 QA 后仍以 FF 17 主动帧应答，故两种帧都解析并统一为 ug/m3。 */
static const uint8_t ZE_SET_QA[9]  = {0xFF,0x01,0x78,0x41,0x00,0x00,0x00,0x00,0x46};
static const uint8_t ZE_QUESTION[9] = {0xFF,0x01,0x86,0x00,0x00,0x00,0x00,0x00,0x79};

static uint8_t ze_checksum(const uint8_t *buf)
{
    uint8_t sum = 0;
    for (int i = 1; i <= 7; i++) sum = (uint8_t)(sum + buf[i]);
    return (uint8_t)((~sum) + 1);
}

static bool ze_read(float *hcho_ugm3)
{
    if (!s_ze_ok) return false;

    uart_flush_input(ZE_UART);
    if (uart_write_bytes(ZE_UART, ZE_QUESTION, 9) != 9) return false;

    uint8_t buf[32];
    int got = uart_read_bytes(ZE_UART, buf, sizeof(buf), pdMS_TO_TICKS(ZE_RESP_TIMEOUT_MS));
    if (got >= 9) {
        /* 帧同步：在缓冲中回溯查找合法的 FF 86 / FF 17 帧 */
        for (int off = 0; off + 9 <= got; off++) {
            if (buf[off] != 0xFF) continue;
            uint8_t cmd = buf[off + 1];
            if (cmd != 0x86 && cmd != 0x17) continue;
            if (buf[off + 8] != ze_checksum(buf + off)) continue;

            float ug;
            if (cmd == 0x86) {
                /* 问答应答：Byte2..3 = ug/m3 */
                ug = (float)(((uint16_t)buf[off + 2] << 8) | buf[off + 3]);
            } else {
                /* 主动上传帧：Byte2=单位(0x04=ppb)，Byte4..5=ppb
                 * 1 ppm = 1.25 mg/m3 => 1 ppb = 1.25 ug/m3 */
                if (buf[off + 2] != 0x04) continue;
                uint16_t ppb = (uint16_t)(((uint16_t)buf[off + 4] << 8) | buf[off + 5]);
                ug = (float)ppb * 1.25f;
            }
            *hcho_ugm3 = ug;
            s_ze_fail_streak = 0;
            return true;
        }
        ESP_LOGW(TAG, "ze08 bad frame/checksum");
    }
    s_ze_fail_streak++;
    return false;
}

/* ---------------- 初始化 ---------------- */
static void uart_setup(int num, int tx, int rx, int baud)
{
    uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(num, 512, 512, 0, NULL, 0);
    if (err == ESP_OK) err = uart_param_config(num, &cfg);
    if (err == ESP_OK) err = uart_set_pin(num, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart%d init failed: %s", num, esp_err_to_name(err));
    }
}

bool daikin_sensors_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(100));   /* 传感器上电就绪裕量 */

    /* ---- 位敲扫描两条总线，锁定各器件 ---- */
    int n_th = bb_scan_full(TH_SDA, TH_SCL, "th_bus 19/21");
    int n_pm = bb_scan_full(PM_SDA, PM_SCL, "pm25_bus 23/22");

    int r40 = bb_probe(TH_SDA, TH_SCL, HDC1080_ADDR);
    int r58 = bb_probe(TH_SDA, TH_SCL, SGP30_ADDR);
    int r28 = bb_probe(PM_SDA, PM_SCL, PM_ADDR);
    ESP_LOGI(TAG, "probe: hdc1080@19/21=%s sgp30@19/21=%s pm@23/22=%s (n_th=%d n_pm=%d)",
             bb_str(r40), bb_str(r58), bb_str(r28), n_th, n_pm);

    if (r40 == 0) {
        s_th_sda = TH_SDA; s_th_scl = TH_SCL;
        s_th_ok = true;
    } else {
        /* 冷启动偶发不应答：等 50ms 重试一次 */
        vTaskDelay(pdMS_TO_TICKS(50));
        r40 = bb_probe(TH_SDA, TH_SCL, HDC1080_ADDR);
        if (r40 == 0) {
            s_th_sda = TH_SDA; s_th_scl = TH_SCL;
            s_th_ok = true;
            ESP_LOGI(TAG, "hdc1080 ACK on retry");
        }
    }

    if (r58 == 0) {
        s_sgp_sda = TH_SDA; s_sgp_scl = TH_SCL;
        s_sgp_ok = true;
        /* Init Air Quality：上电一次，之后 15s 内读数无效 */
        int rc = sgp_cmd(s_sgp_sda, s_sgp_scl, 0x20, 0x03);
        vTaskDelay(pdMS_TO_TICKS(SGP_INIT_MS));
        s_sgp_ready_at = (uint32_t)(esp_timer_get_time() / 1000) + SGP_WARMUP_S * 1000;
        ESP_LOGI(TAG, "sgp30 init_air_quality rc=%d, ready in %ds", rc, SGP_WARMUP_S);
    }

    if (r28 == 0) {
        s_pm_sda = PM_SDA; s_pm_scl = PM_SCL;
        s_pm_ok = true;
    }

    /* ---- UART1: CM1106 CO2 ---- */
    uart_setup(CM_UART, CM_TX_PIN, CM_RX_PIN, CM_BAUD);
    s_co2_ok = true;

    /* ---- UART2: ZE08-CH2O 甲醛（可选模块，不在场不影响其它读数） ---- */
    uart_setup(ZE_UART, ZE_TX_PIN, ZE_RX_PIN, ZE_BAUD);
    s_ze_ok = true;
    uart_write_bytes(ZE_UART, ZE_SET_QA, 9);       /* 设 QA 模式 */
    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "init done: hdc1080=%d sgp30=%d pm=%d co2=%d ze08=%d",
             s_th_ok, s_sgp_ok, s_pm_ok, s_co2_ok, s_ze_ok);
    return s_th_ok || s_co2_ok;
}

/** ZE08 连续 6 轮（约 60s）无应答 → 对调 TX/RX 再试（兼容模块接反） */
static void ze_maybe_swap(void)
{
    if (s_ze_swapped || s_ze_fail_streak < 6) return;
    s_ze_swapped = true;
    s_ze_fail_streak = 0;
    ESP_LOGW(TAG, "ze08 no response x6 -> swap TX/RX (%d<->%d)", ZE_TX_PIN, ZE_RX_PIN);
    uart_driver_delete(ZE_UART);
    uart_setup(ZE_UART, ZE_RX_PIN, ZE_TX_PIN, ZE_BAUD);
    uart_write_bytes(ZE_UART, ZE_SET_QA, 9);
    vTaskDelay(pdMS_TO_TICKS(100));
}

/** 串口 scan 命令：运行期重扫两条总线 + 重探三个地址，并重新锁定 HDC1080/SGP30/PM */
void daikin_sensors_rescan(void)
{
    int n_th = bb_scan_full(TH_SDA, TH_SCL, "th_bus 19/21");
    int n_pm = bb_scan_full(PM_SDA, PM_SCL, "pm25_bus 23/22");
    int r40 = bb_probe(TH_SDA, TH_SCL, HDC1080_ADDR);
    int r58 = bb_probe(TH_SDA, TH_SCL, SGP30_ADDR);
    int r28 = bb_probe(PM_SDA, PM_SCL, PM_ADDR);
    ESP_LOGI(TAG, "rescan: hdc1080=%s sgp30=%s pm=%s (n_th=%d n_pm=%d)",
             bb_str(r40), bb_str(r58), bb_str(r28), n_th, n_pm);

    if (r40 == 0 && s_th_sda < 0) {
        s_th_sda = TH_SDA; s_th_scl = TH_SCL;
        s_th_ok = true;
        ESP_LOGI(TAG, "HDC1080 attached -> enabled");
    }
    if (r58 == 0 && s_sgp_sda < 0) {
        s_sgp_sda = TH_SDA; s_sgp_scl = TH_SCL;
        s_sgp_ok = true;
        sgp_cmd(s_sgp_sda, s_sgp_scl, 0x20, 0x03);
        s_sgp_ready_at = (uint32_t)(esp_timer_get_time() / 1000) + SGP_WARMUP_S * 1000;
        ESP_LOGI(TAG, "SGP30 attached -> init_air_quality, ready in %ds", SGP_WARMUP_S);
    }
    if (r28 == 0 && s_pm_sda < 0) {
        s_pm_sda = PM_SDA; s_pm_scl = PM_SCL;
        s_pm_ok = true;
        ESP_LOGI(TAG, "PM attached -> enabled");
    }
    ESP_LOGI(TAG, "after rescan: hdc1080=%d sgp30=%d pm=%d co2=%d ze08=%d",
             s_th_ok, s_sgp_ok, s_pm_ok, s_co2_ok, s_ze_ok);
}

/* ---------------- 总读 ---------------- */
int daikin_sensors_read(int16_t *temp_x10, uint8_t *hum_pct, uint16_t *co2_ppm,
                        uint16_t *pm25_ugm3, float *tvoc_ugm3, float *hcho_ugm3)
{
    int mask = 0;
    if (hdc1080_read(temp_x10, hum_pct)) mask |= DAIKIN_SENS_TH;
    if (cm1106_read(co2_ppm))            mask |= DAIKIN_SENS_CO2;
    if (pm_read(pm25_ugm3))              mask |= DAIKIN_SENS_PM;
    if (tvoc_read(tvoc_ugm3))            mask |= DAIKIN_SENS_TVOC;
    if (ze_read(hcho_ugm3))              mask |= DAIKIN_SENS_HCHO;
    else ze_maybe_swap();
    return mask;
}

/* v6：单独读一次 HDC1080 原始值（补偿前），供串口 raw 命令现场标定用。
 * 走与 sensor_tick 完全相同的读取路径，所以能拿到"传感器真实感受值"。 */
bool daikin_sensors_read_th_raw(int16_t *temp_x10, uint8_t *hum_pct)
{
    if (s_th_sda < 0) return false;
    return hdc1080_read(temp_x10, hum_pct);
}

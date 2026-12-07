/**
 * @file sensors.c
 * @brief 大金 BRY88AA151K / BRY88AB151K 板载传感器驱动
 *
 * HDC1080：TI 标准流程 —— 写指针 0x00 → 等转换（≤15ms）→ 连读 4 字节。
 * CM1106：查询帧 {0x11,0x01,0x01,CRC}，应答 8 字节，ppm=DF1<<8|DF2。
 * PM2005/PM2105：I2C 0x28 @23/22，连读 12 字节帧（协议同严泽远 ESPHome 头文件），
 *   buf[0]=0x16 帧头，buf[2]=状态（0x80=测量完成），PM2.5=buf[5]<<8|buf[6]。
 *   银色金属壳=PM2005、黑色塑料壳=PM2105，两者读帧协议一致，一个驱动通吃。
 * TGS2602 TVOC：ADC1_CH6(GPIO34)，复刻 ESPHome yaml 的基线差分算法：
 *   tvoc_ugm3 = (adc_v - baseline_v) * 3000，baseline 取历史最小值（自动跟降），
 *   预热 ~40s 内不发布，封顶 5000 µg/m³。
 *
 * ★★GPIO34 只做 ADC，绝不当按键（2026-12-03 血泪教训）：
 *   TGS2602 预热期电压缓慢爬升，会长时间停在数字电平阈值附近，
 *   任何「数字读 GPIO34 / 电压偏离空闲」的按键判定都会持续误判为「按住」，
 *   进而每 40ms 重启一次 BLE 广播 → 一个完整广播包都发不出去 → 米家永远无数据；
 *   更糟的是曾误触发长按恢复出厂，擦掉米家绑定身份。
 *   AA 板真实面板键（RESET）在 GPIO19，由 app_main.c 单独处理，与本文件无关。
 *   本文件对 GPIO34 只做 adc_oneshot_read，不做任何 gpio_config。
 *
 * ★AA 板实测（2026-12-03 完整开机日志）：
 *   AA 版 yaml 只有一条 I2C：pm25_bus(23/22)；th_bus(19/21) 是 AB 版专属。
 *   真实 HDC1080(0x40) 与 PM2005(0x28) 同挂 23/22 —— 位敲全地址扫描
 *   稳定报「bb 23/22: 2 dev 0x28 0x40」，读也走这条总线。
 *   19/21 上偶发的 0x40「ACK」是浮空线假应答（同轮扫描曾报 112 个假设备）。
 *   因此本驱动固定用 23/22，不再探测 19/21（19 是按键线，拉成 I2C 会误触发）。
 */
#include "sensors.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DAIKIN_SENS";

/* AA 板唯一 I2C 总线（温湿度 + PM 同挂）；19/21 是 AB 版 th_bus，AA 上勿动 */
#define PM_SDA         23
#define PM_SCL         22
#define I2C_SDA        PM_SDA
#define I2C_SCL        PM_SCL
#define HDC1080_ADDR   0x40
#define HDC1080_CONV_MS 20
#define PM_ADDR        0x28           /* PM2005 / PM2105 读帧地址 */
#define PM_FRAME_LEN   12

#define CM_UART        UART_NUM_1
#define CM_TX_PIN      17
#define CM_RX_PIN      16
#define CM_BAUD        9600
#define CM_RESP_TIMEOUT_MS 300

static i2c_master_bus_handle_t s_bus;       /* 实际挂 HDC1080 的总线 */
static i2c_master_dev_handle_t s_hdc;
static bool s_i2c_ok;
static bool s_uart_ok;
static int  s_th_fail_streak;
static uint32_t s_last_diag;
static bool s_diag_running;

/* PM / TVOC 通道：实现在本文件后半部分，init 里先调用，这里前向声明 */
static void pm_init(void);
static void tvoc_init(void);
static bool s_pm_bb;
static i2c_master_bus_handle_t s_pm_bus;
static i2c_master_dev_handle_t s_pm_dev;
static bool s_adc_ok;

static uint8_t cm_crc(const uint8_t *buf, int len)
{
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) sum += buf[i];
    return (uint8_t)(256 - sum);
}

/** 扫描一条总线，返回发现数；found_addrs 可为 NULL */
static int i2c_scan_on(i2c_master_bus_handle_t bus, uint8_t *found_addrs, int max_n)
{
    int found = 0;
    char list[80];
    size_t pos = 0;
    list[0] = '\0';
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus, addr, pdMS_TO_TICKS(15)) == ESP_OK) {
            if (found < max_n && found_addrs) found_addrs[found] = addr;
            found++;
            if (pos < sizeof(list) - 6) {
                pos += snprintf(list + pos, sizeof(list) - pos, " %02X", addr);
            }
        }
    }
    ESP_LOGI(TAG, "i2c scan: %d dev%s", found, found ? list : " (empty)");
    return found;
}

/** 打印总线静态状态：引脚预留 + 空闲电平（只读，不改配置；19 是按键线勿动） */
static void diag_bus_state(void)
{
    ESP_LOGI(TAG, "diag: rsv 23=%d 22=%d | idle SDA23=%d SCL22=%d",
             (int)esp_gpio_is_reserved(BIT64(23)),
             (int)esp_gpio_is_reserved(BIT64(22)),
             gpio_get_level(23), gpio_get_level(22));
}

/* ---------------- bit-bang I2C 探针（绕开 I2C 外设） ----------------
 * 判据：总线空闲高 + 位敲发 START/地址后第 9 个时钟读 SDA：
 *   SDA=0 → 设备 ACK（硬件通，问题在驱动）
 *   SDA=1 → 无 ACK（线没接到设备 / 设备没上电）
 */
#define BB_HALF_US  5   /* ~100kHz：半周期 5µs */

static void bb_delay(void)
{
    esp_rom_delay_us(BB_HALF_US);
}

/** 位敲探测一个 7-bit 地址；返回 0=ACK, 1=NACK, 2=总线异常 */
static int bb_probe(int sda, int scl, uint8_t addr7)
{
    /* 配成开漏 GPIO，先释放两线 */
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

    /* START: SDA 1→0 while SCL=1 */
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 0); bb_delay();

    /* 地址字节 MSB first，R/W=0（写） */
    uint8_t byte = (uint8_t)(addr7 << 1);
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(sda, (byte >> i) & 1);
        bb_delay();
        gpio_set_level(scl, 1); bb_delay();
        gpio_set_level(scl, 0); bb_delay();
    }

    /* 第 9 时钟读 ACK：释放 SDA，抬 SCL，读电平 */
    gpio_set_level(sda, 1);
    bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    int ack = gpio_get_level(sda);      /* 0 = ACK */
    gpio_set_level(scl, 0); bb_delay();

    /* STOP: SDA 0→1 while SCL=1 */
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    gpio_set_level(sda, 1); bb_delay();

    return ack == 0 ? 0 : 1;
}

static const char *bb_str(int r)
{
    return r == 0 ? "ACK" : (r == 1 ? "NACK" : "BUS-STUCK");
}

/** 配置引脚为开漏并释放两线（位敲前置） */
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

/** 全地址位敲扫描，只打印 ACK 的设备；返回发现数 */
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

/* ---- 位敲读写原语（绕开坏掉的 I2C 外设） ---- */

/** 发 START + addr+(R/W)，rw=0 写 / rw=1 读；成功返回 0，NACK 返回 1 */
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
    gpio_set_level(sda, 1); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    int ack = gpio_get_level(sda);
    gpio_set_level(scl, 0); bb_delay();
    return ack == 0 ? 0 : 1;
}

/** 写方向 START（兼容旧调用） */
static int bb_start_w(int sda, int scl, uint8_t addr7)
{
    return bb_start_rw(sda, scl, addr7, 0);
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

/** STOP */
static void bb_stop(int sda, int scl)
{
    gpio_set_level(sda, 0); bb_delay();
    gpio_set_level(scl, 1); bb_delay();
    gpio_set_level(sda, 1); bb_delay();
}

/**
 * 位敲读 HDC1080：写指针 0x00 → 等 20ms → 读 4 字节（温+湿）。
 * 成功写入出参并返回 true。
 */
static bool bb_read_hdc1080(int sda, int scl, int16_t *temp_x10, uint8_t *hum_pct)
{
    if (bb_start_w(sda, scl, HDC1080_ADDR) != 0) {
        bb_stop(sda, scl);
        return false;
    }
    if (bb_write_byte(sda, scl, 0x00) != 0) {     /* 指向温度寄存器 */
        bb_stop(sda, scl);
        return false;
    }
    bb_stop(sda, scl);
    vTaskDelay(pdMS_TO_TICKS(HDC1080_CONV_MS));

    /* ★读数据必须用读地址（R/W=1），不是写地址 —— 否则设备 NACK */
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
    ESP_LOGI(TAG, "hdc raw: t=%02X%02X h=%02X%02X", t_h, t_l, h_h, h_l);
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

/** 记住位敲可用的温湿度总线（找不到硬件驱动时的备用路径） */
static int s_bb_sda = -1, s_bb_scl = -1;

/** 全地址位敲扫描 23/22（AA 板唯一 I2C），锁定 HDC1080 */
static void bb_scan_all(void)
{
    vTaskDelay(pdMS_TO_TICKS(100));   /* 传感器上电就绪裕量 */

    int n = bb_scan_full(PM_SDA, PM_SCL, "bb 23/22");

    /* 0x40 单独重试一次（冷启动偶发不应答） */
    int r40 = bb_probe(PM_SDA, PM_SCL, HDC1080_ADDR);
    ESP_LOGI(TAG, "bb 0x40 retry on 23/22 -> %s", bb_str(r40));
    if (r40 == 0) {
        s_bb_sda = PM_SDA; s_bb_scl = PM_SCL;
        ESP_LOGI(TAG, "HDC1080 reachable via bitbang on %d/%d", s_bb_sda, s_bb_scl);
    } else {
        ESP_LOGW(TAG, "HDC1080 0x40 not ACKing on 23/22 (n=%d)", n);
    }
}

/** 临时建一条总线扫描后销毁（不与常驻 bus 冲突） */
static int scan_pins(int sda, int scl, const char *name, uint8_t *found, int max_n)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port = -1,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s init fail: %s", name, esp_err_to_name(err));
        return -1;
    }
    ESP_LOGI(TAG, "%s (%d/%d):", name, sda, scl);
    int n = i2c_scan_on(bus, found, max_n);
    i2c_del_master_bus(bus);
    return n;
}

/**
 * 定位 0x40：只扫 23/22（AA 板唯一 I2C；19 是 RESET 按键线，勿动）。
 * 返回 true 表示找到并已创建 s_bus/s_hdc。
 */
static bool locate_hdc1080(void)
{
    uint8_t found[8];

    int n = scan_pins(PM_SDA, PM_SCL, "pm_bus 23/22", found, 8);
    int hit = -1;
    for (int i = 0; i < n && i < 8; i++) if (found[i] == HDC1080_ADDR) { hit = 1; break; }
    int sda = PM_SDA, scl = PM_SCL;

    if (hit < 0) {
        ESP_LOGE(TAG, "HDC1080 0x40 NOT FOUND on 23/22");
        return false;
    }
    ESP_LOGI(TAG, "HDC1080 located on %d/%d", sda, scl);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &s_bus) != ESP_OK) {
        ESP_LOGE(TAG, "bus create fail on %d/%d", sda, scl);
        return false;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = HDC1080_ADDR,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(s_bus, &dev_cfg, &s_hdc) != ESP_OK) {
        ESP_LOGE(TAG, "hdc1080 add fail");
        return false;
    }
    return true;
}

bool daikin_sensors_init(void)
{
    diag_bus_state();
    bb_scan_all();              /* 位敲先行：全地址扫描 + 锁定 0x40 所在总线 */
    /* 位敲能找到 0x40 就直接用位敲路径（硬件 I2C 外设当前不可靠） */
    if (s_bb_sda >= 0) {
        s_i2c_ok = true;
        ESP_LOGI(TAG, "TH path: bitbang on %d/%d (hw i2c skipped)", s_bb_sda, s_bb_scl);
    } else {
        s_i2c_ok = locate_hdc1080();   /* 位敲没找到才试外设（大概率也空） */
    }

    /* ---- CM1106 @ UART1 ---- */
    uart_config_t uart_cfg = {
        .baud_rate = CM_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(CM_UART, 512, 512, 0, NULL, 0);
    if (err == ESP_OK) err = uart_param_config(CM_UART, &uart_cfg);
    if (err == ESP_OK) err = uart_set_pin(CM_UART, CM_TX_PIN, CM_RX_PIN,
                                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    s_uart_ok = (err == ESP_OK);
    if (!s_uart_ok) ESP_LOGE(TAG, "cm1106 uart init failed: %s", esp_err_to_name(err));

    /* ---- PM2005/2105 @ 23/22 + TGS2602 @ ADC34 ----
     * 定义在本函数之后，用文件尾部的前向声明块（见文件末尾）。 */
    pm_init();
    tvoc_init();

    ESP_LOGI(TAG, "init done: hdc1080=%d cm1106=%d pm=%d tvoc=%d",
             s_i2c_ok, s_uart_ok, (s_pm_bb || s_pm_dev != NULL), s_adc_ok);
    return s_i2c_ok || s_uart_ok;
}

/** 读数连续失败时的运行期复诊（每 60s 最多一次） */
static void mayberediag(void)
{
    if (s_diag_running || !s_th_fail_streak) return;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_th_fail_streak < 3 && s_last_diag != 0) return;
    if (s_last_diag && (now - s_last_diag) < 60000) return;
    s_last_diag = now;
    s_diag_running = true;
    ESP_LOGW(TAG, "TH fail streak=%d -> re-diag", s_th_fail_streak);
    diag_bus_state();
    /* 在已建总线上复扫（若总线还活着） */
    if (s_i2c_ok && s_bus) {
        ESP_LOGI(TAG, "rescan on live bus:");
        i2c_scan_on(s_bus, NULL, 0);
    }
    s_diag_running = false;
}

static bool hdc1080_read(int16_t *temp_x10, uint8_t *hum_pct)
{
    /* 主路径：位敲（硬件外设当前全 timeout，位敲已被 0x58 ACK 证明可靠） */
    if (s_bb_sda >= 0) {
        if (bb_read_hdc1080(s_bb_sda, s_bb_scl, temp_x10, hum_pct)) {
            s_th_fail_streak = 0;
            return true;
        }
        s_th_fail_streak++;
        ESP_LOGW(TAG, "bb hdc1080 fail#%d", s_th_fail_streak);
        mayberediag();
        return false;
    }

    /* 后备：硬件 I2C 外设 */
    if (!s_i2c_ok || !s_hdc) return false;

    uint8_t reg = 0x00;
    esp_err_t err = i2c_master_transmit(s_hdc, &reg, 1, pdMS_TO_TICKS(50));
    if (err != ESP_OK) {
        s_th_fail_streak++;
        ESP_LOGW(TAG, "hdc1080 tx: %s (fail#%d)", esp_err_to_name(err), s_th_fail_streak);
        mayberediag();
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(HDC1080_CONV_MS));

    uint8_t buf[4];
    err = i2c_master_receive(s_hdc, buf, 4, pdMS_TO_TICKS(50));
    if (err != ESP_OK) {
        s_th_fail_streak++;
        ESP_LOGW(TAG, "hdc1080 rx: %s (fail#%d)", esp_err_to_name(err), s_th_fail_streak);
        mayberediag();
        return false;
    }

    uint16_t t_raw = ((uint16_t)buf[0] << 8) | buf[1];
    uint16_t h_raw = ((uint16_t)buf[2] << 8) | buf[3];
    float t = ((float)t_raw / 65536.0f) * 165.0f - 40.0f;
    float h = ((float)h_raw / 65536.0f) * 100.0f;

    if (t_raw == 0x0000 || t_raw == 0xFFFF) return false;
    if (t < -40.0f || t > 85.0f) return false;
    if (h < 0.0f) h = 0.0f;
    if (h > 100.0f) h = 100.0f;

    *temp_x10 = (int16_t)(t * 10.0f + (t >= 0 ? 0.5f : -0.5f));
    *hum_pct = (uint8_t)(h + 0.5f);
    s_th_fail_streak = 0;
    return true;
}

static bool cm1106_read(uint16_t *co2_ppm)
{
    if (!s_uart_ok) return false;

    uint8_t cmd[4] = { 0x11, 0x01, 0x01, 0x00 };
    cmd[3] = cm_crc(cmd, 3);

    uart_flush_input(CM_UART);
    if (uart_write_bytes(CM_UART, cmd, 4) != 4) return false;

    uint8_t resp[8];
    int got = uart_read_bytes(CM_UART, resp, 8, pdMS_TO_TICKS(CM_RESP_TIMEOUT_MS));
    if (got != 8) return false;
    if (resp[0] != 0x16 || resp[1] != 0x05 || resp[2] != 0x01) return false;
    if (resp[7] != cm_crc(resp, 7)) return false;

    *co2_ppm = ((uint16_t)resp[3] << 8) | resp[4];
    return true;
}

/* ================= PM2005 / PM2105 粉尘（I2C 0x28 @ 23/22） =================
 * 帧协议与严泽远 ESPHome pm2005.h / pm2105.h 一致：连读 12 字节，
 * buf[0]=0x16 帧头、buf[2]=状态（1 关闭 / 2 故障 / 3 测量中 / 0x80 完成）、
 * PM2.5 = buf[5]<<8 | buf[6]（µg/m³），PM10 = buf[7]<<8 | buf[8]。
 * 主路径位敲（与 HDC1080 同策略，绕开不可靠的硬件 I2C 外设），
 * 位敲不通再试硬件外设。测量中(3)也照发当前值 —— 与原 ESPHome 行为一致。 */

/* s_pm_bb / s_pm_bus / s_pm_dev 已在文件头部声明（init 先于实现） */
static uint8_t s_pm_last_status = 0xFF;

/** 位敲连读 PM 传感器 12 字节帧 */
static bool bb_read_pm(uint8_t *buf)
{
    if (bb_start_rw(PM_SDA, PM_SCL, PM_ADDR, 1) != 0) {
        bb_stop(PM_SDA, PM_SCL);
        return false;
    }
    for (int i = 0; i < PM_FRAME_LEN; i++) {
        buf[i] = bb_read_byte(PM_SDA, PM_SCL, i < PM_FRAME_LEN - 1);
    }
    bb_stop(PM_SDA, PM_SCL);
    return true;
}

static bool pm_read(uint16_t *pm25_ugm3)
{
    uint8_t buf[PM_FRAME_LEN];
    bool got = false;

    if (s_pm_bb) {
        got = bb_read_pm(buf);
    } else if (s_pm_dev) {
        got = (i2c_master_receive(s_pm_dev, buf, PM_FRAME_LEN,
                                  pdMS_TO_TICKS(100)) == ESP_OK);
    }
    if (!got) return false;

    if (buf[0] != 0x16) return false;               /* 帧头不对：总线错位/无设备 */

    if (buf[2] != s_pm_last_status) {
        s_pm_last_status = buf[2];
        const char *st = buf[2] == 0x80 ? "completed" :
                         buf[2] == 3    ? "detecting" :
                         buf[2] == 1    ? "closed"    :
                         buf[2] == 2    ? "malfunction" : "unknown";
        ESP_LOGI(TAG, "pm sensor status: 0x%02X (%s)", buf[2], st);
    }
    if (buf[2] == 1 || buf[2] == 2) return false;   /* 关闭/故障：数据无效 */

    uint16_t v = ((uint16_t)buf[5] << 8) | buf[6];
    if (v > 1000) return false;                     /* PM2005/2105 量程 0~1000 */
    *pm25_ugm3 = v;
    return true;
}

/** 初始化 PM 通道：先位敲探 0x28，不通再建硬件总线 */
static void pm_init(void)
{
    int r = bb_probe(PM_SDA, PM_SCL, PM_ADDR);
    ESP_LOGI(TAG, "pm 0x28 probe on %d/%d -> %s", PM_SDA, PM_SCL, bb_str(r));
    if (r == 0) {
        s_pm_bb = true;
        return;
    }
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = PM_SDA,
        .scl_io_num = PM_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &s_pm_bus) != ESP_OK) {
        ESP_LOGW(TAG, "pm hw bus create fail");
        return;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PM_ADDR,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(s_pm_bus, &dev_cfg, &s_pm_dev) != ESP_OK) {
        ESP_LOGW(TAG, "pm hw dev add fail");
        s_pm_dev = NULL;
    }
}

/* ================= TGS2602 TVOC（ADC1_CH6 / GPIO34，纯模拟通道） =================
 * 复刻 ESPHome yaml 算法：
 *   baseline = 历史最小电压（只降不升，清洁空气时自动归零）
 *   tvoc_ugm3 = (v - baseline) * 3000，封顶 5000（yaml tvocmax 默认值）
 *   预热：前 4 轮采样（10s/轮 ≈ 40s，yaml skip_initial:12 × 3s）只喂基线不发布
 * ★这里不做任何按键判定：GPIO34 是纯 ADC，面板键在 GPIO19（见 app_main.c）。 */

#define TVOC_ADC_UNIT      ADC_UNIT_1
#define TVOC_ADC_CHAN      ADC_CHANNEL_6      /* GPIO34 */
#define TVOC_WARMUP_ROUNDS 4                  /* 轮询 10s/轮 × 4 ≈ 40s（yaml 12×3s≈36s） */
#define TVOC_MAX_UG        5000.0f

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_adc_cali;
/* s_adc_ok 已在文件头部声明 */
static float s_tvoc_baseline = -1.0f;
static int   s_tvoc_rounds;

static void tvoc_init(void)
{
    adc_oneshot_unit_init_cfg_t u = { .unit_id = TVOC_ADC_UNIT };
    if (adc_oneshot_new_unit(&u, &s_adc) != ESP_OK) {
        ESP_LOGW(TAG, "tvoc adc unit init fail");
        return;
    }
    adc_oneshot_chan_cfg_t ch = {
        .atten = ADC_ATTEN_DB_12,             /* 0~3.3V 全程（yaml attenuation:auto） */
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(s_adc, TVOC_ADC_CHAN, &ch) != ESP_OK) {
        ESP_LOGW(TAG, "tvoc adc chan cfg fail");
        return;
    }
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = TVOC_ADC_UNIT,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal, &s_adc_cali) != ESP_OK)
        s_adc_cali = NULL;
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cal = {
        .unit_id = TVOC_ADC_UNIT,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cal, &s_adc_cali) != ESP_OK)
        s_adc_cali = NULL;
#endif
    s_adc_ok = true;

    /* 首采一次只为打印上电电压，便于判断 TGS2602 是否在加热 */
    int raw = 0, mv = 0;
    float v0 = -1.0f;
    if (adc_oneshot_read(s_adc, TVOC_ADC_CHAN, &raw) == ESP_OK) {
        if (s_adc_cali &&
            adc_cali_raw_to_voltage(s_adc_cali, raw, &mv) == ESP_OK) {
            v0 = (float)mv / 1000.0f;
        } else {
            v0 = (float)raw * 3.3f / 4095.0f;
        }
    }
    ESP_LOGI(TAG, "tvoc adc ready, poweron=%.3fV (GPIO34 = ADC only, key is GPIO19)",
             (double)v0);
}

static bool tvoc_read(float *tvoc_ugm3)
{
    if (!s_adc_ok) return false;

    /* 4 次采样取中值近似（yaml median 滤波的轻量版）：读 4 取平均，抗毛刺 */
    int raw = 0, mv = 0, acc = 0, n = 0;
    for (int i = 0; i < 4; i++) {
        if (adc_oneshot_read(s_adc, TVOC_ADC_CHAN, &raw) == ESP_OK) {
            if (s_adc_cali &&
                adc_cali_raw_to_voltage(s_adc_cali, raw, &mv) == ESP_OK) {
                acc += mv;
            } else {
                acc += (int)((float)raw * 3300.0f / 4095.0f);
            }
            n++;
        }
    }
    if (n == 0) return false;
    float v = (float)acc / (float)n / 1000.0f;

    if (s_tvoc_baseline < 0.0f || v < s_tvoc_baseline) s_tvoc_baseline = v;
    s_tvoc_rounds++;
    if (s_tvoc_rounds <= TVOC_WARMUP_ROUNDS) return false;   /* 预热期只喂基线 */

    float ug = (v - s_tvoc_baseline) * 3000.0f;
    if (ug < 0.0f) ug = 0.0f;
    if (ug > TVOC_MAX_UG) ug = TVOC_MAX_UG;
    *tvoc_ugm3 = ug;
    return true;
}

int daikin_sensors_read(int16_t *temp_x10, uint8_t *hum_pct, uint16_t *co2_ppm,
                        uint16_t *pm25_ugm3, float *tvoc_ugm3)
{
    int mask = 0;
    if (hdc1080_read(temp_x10, hum_pct)) mask |= DAIKIN_SENS_TH;
    if (cm1106_read(co2_ppm))            mask |= DAIKIN_SENS_CO2;
    if (pm_read(pm25_ugm3))              mask |= DAIKIN_SENS_PM;
    if (tvoc_read(tvoc_ugm3))            mask |= DAIKIN_SENS_TVOC;
    return mask;
}

/**
 * @file sensors.h
 * @brief 大金 BRY88AB151K（AB 版）板载传感器读数
 *        HDC1080 温湿度 + CM1106 CO2 + PM2005/PM2105 粉尘 + SGP30 TVOC
 *        + ZE08-CH2O 甲醛（可选模块 BRY88HA111）
 *
 * ★AB 版硬件（来源：louliangsheng/daikin-air-sensor 的
 *   daikin-bry88ab151k.yaml / daikin-bry88ab151k-ch2o.yaml）：
 *   th_bus   I2C  SDA=19 SCL=21  → HDC1080 0x40 + SGP30 0x58（同挂）
 *   pm25_bus I2C  SDA=23 SCL=22  → PM2005/2105 0x28
 *   CM1106   UART1 TX=17 RX=16  9600 8N1
 *   ZE08     UART  TX=18 RX=5   9600 8N1（★上游头文件注释写的 tx 5 rx 18，
 *            以 yaml 为准：yaml 是 tx_pin:18 rx_pin:5；若读不到对调即可）
 *   RESET 面板键 GPIO34（★AB 版专属，AA 版是 GPIO19；由 app_main.c 处理）
 *
 * ★与 AA 版的本质差异（AA 版见 airm_daikin/main/sensors.c）：
 *   - AA 版只有一条 I2C(23/22)，HDC1080 与 PM 同挂；AB 版是两条独立总线
 *   - AA 版 TVOC 是 TGS2602 模拟输出(ADC GPIO34)；AB 版是数字 SGP30(I2C)
 *   - AB 版 GPIO19 是 th_bus SDA，绝不能再配成按键上拉输入
 *   - AB 版 GPIO34 是按键，不再是 ADC 通道
 */
#ifndef DAIKIN_SENSORS_H
#define DAIKIN_SENSORS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 读数结果位掩码 */
#define DAIKIN_SENS_TH   0x01   /* 温湿度读数有效 */
#define DAIKIN_SENS_CO2  0x02   /* CO2 读数有效 */
#define DAIKIN_SENS_PM   0x04   /* PM2.5 读数有效 */
#define DAIKIN_SENS_TVOC 0x08   /* TVOC 读数有效（预热完成后才置位） */
#define DAIKIN_SENS_HCHO 0x10   /* 甲醛读数有效（模块在场且应答时） */

/** 初始化两条 I2C + UART1(CO2) + UART2(甲醛) + SGP30，打印扫描结果。 */
bool daikin_sensors_init(void);

/** 运行期重扫两条 I2C 总线并重新锁定 HDC1080 / SGP30 / PM（串口 scan 命令调用）。
 *  热插拔传感器后不用重启。 */
void daikin_sensors_rescan(void);

/** SGP30 最近一次原始读数（TVOC ppb / CO2-equivalent ppm），用于判断传感器是否在工作。 */
uint16_t daikin_sensors_sgp_tvoc_ppb(void);
uint16_t daikin_sensors_sgp_co2_ppm(void);

/**
 * 读一轮传感器。返回位掩码：TH / CO2 / PM / TVOC / HCHO。
 * 只有对应位置位时，该组出参才是有效值；各组互不影响。
 * @param temp_x10   温度 ×10（如 256 = 25.6℃）      [TH 有效时]
 * @param hum_pct    湿度整数百分比                   [TH 有效时]
 * @param co2_ppm    CO2 ppm                          [CO2 有效时]
 * @param pm25_ugm3  PM2.5 µg/m³                      [PM 有效时]
 * @param tvoc_ugm3  TVOC µg/m³（SGP30 ppb × 0.5 ≈ µg/m³，再 ×3 放大） [TVOC 有效时]
 * @param hcho_ugm3  甲醛 µg/m³（ZE08 原始 ug/m3 字段）  [HCHO 有效时]
 */
int daikin_sensors_read(int16_t *temp_x10, uint8_t *hum_pct, uint16_t *co2_ppm,
                        uint16_t *pm25_ugm3, float *tvoc_ugm3, float *hcho_ugm3);

/** v6：单独读一次 HDC1080 原始温湿度（补偿前，未做 offset/multiply）。
 *  用于串口 raw 命令现场标定：对照补偿前后值确定合适的温度偏移量。 */
bool daikin_sensors_read_th_raw(int16_t *temp_x10, uint8_t *hum_pct);

#ifdef __cplusplus
}
#endif
#endif /* DAIKIN_SENSORS_H */

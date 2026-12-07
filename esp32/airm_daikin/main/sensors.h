/**
 * @file sensors.h
 * @brief 大金 BRY88AA151K / BRY88AB151K 板载传感器读数
 *        （HDC1080 温湿度 + CM1106 CO2 + PM2005/PM2105 粉尘 + TGS2602 TVOC）
 *
 * AA 板实测引脚（BRY88AA151K）：
 *   HDC1080       I2C  SDA=23 SCL=22（与 PM 同挂 pm25_bus，地址 0x40）
 *   PM2005/2105   I2C  SDA=23 SCL=22（pm25_bus，地址 0x28，12 字节帧）
 *   CM1106        UART1 RX=16 TX=17  9600 8N1
 *   TGS2602 TVOC  ADC1 GPIO34（纯模拟通道，本模块不做按键判定）
 *   RESET 面板键  GPIO19（由 app_main.c 处理，AB 版此脚才是 th_bus SDA）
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

/** 初始化 I2C 总线 + UART1 + ADC，打印引脚预留状态与两条总线的设备扫描。 */
bool daikin_sensors_init(void);

/**
 * 读一轮传感器。返回位掩码：DAIKIN_SENS_TH / CO2 / PM / TVOC。
 * 只有对应位置位时，该组出参才是有效值；各组互不影响。
 * @param temp_x10   温度 ×10（如 256 = 25.6℃）      [TH 有效时]
 * @param hum_pct    湿度整数百分比                   [TH 有效时]
 * @param co2_ppm    CO2 ppm                          [CO2 有效时]
 * @param pm25_ugm3  PM2.5 µg/m³                      [PM 有效时]
 * @param tvoc_ugm3  TVOC µg/m³（基线差分×3000）      [TVOC 有效时]
 */
int daikin_sensors_read(int16_t *temp_x10, uint8_t *hum_pct, uint16_t *co2_ppm,
                        uint16_t *pm25_ugm3, float *tvoc_ugm3);

#ifdef __cplusplus
}
#endif
#endif /* DAIKIN_SENSORS_H */

/**
 * @file air_convert.h
 * @brief 大金传感器读数 → 树色 shuse.airm.ss006 spec 槽位的换算（纯函数，可 host 测试）
 *
 * 官方 spec 硬约束（2026-11-20 SDK 真机实测，见上游 airm_adv/README）：
 *   温度 3.1001 float  [-30,100] 步长 1（云端取整）
 *   湿度 3.1008 float  [0,100]   步长 0.1
 *   AQI  3.1028 uint16 [0,600]   步长 1
 *   CO2  3.1029 uint16 [0,8000]  步长 1
 *   HCHO 3.1030 float  [0,2]     步长 0.01  ★超范围 → 云端 -704220043 打坏读口
 *   TVOC 3.1031 float  [0,2]     步长 0.01  ★同上
 *
 * 树色 spec 没有 PM2.5 槽位 → PM2.5 按国标 HJ 633-2012 折算成 AQI 上报。
 * 大金 TGS2602 输出 µg/m³ → ÷1000 转 mg/m³ 再夹取到 [0,2]。
 */
#ifndef AIR_CONVERT_H
#define AIR_CONVERT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** PM2.5 24h 浓度(µg/m³) → AQI（HJ 633-2012 分段线性插值，四舍五入）。
 *  入参 <0 视为 0；>500 µg/m³ 封顶 500（爆表段不再外推）。 */
uint16_t air_pm25_to_aqi(float pm25_ugm3);

/** AQI 夹取到树色 spec 官方 range [0,600] */
uint16_t air_clamp_aqi(uint16_t aqi);

/** TVOC µg/m³ → mg/m³，夹取 [0,2]，量化到 0.01 步长（官方 spec） */
float air_tvoc_ug_to_mg(float tvoc_ugm3);

/** CO2 ppm 夹取 [0,8000]（CM1106 预热期 550ppm 属正常值） */
uint16_t air_clamp_co2(uint16_t co2_ppm);

/** 温度 ℃ 夹取 [-30,100]；云端按步长 1 取整，这里保留 0.1 精度供直连页显示 */
float air_clamp_temp(float temp_c);

/** 湿度 % 夹取 [0,100] */
float air_clamp_hum(float hum_pct);

#ifdef __cplusplus
}
#endif
#endif /* AIR_CONVERT_H */

/**
 * @file air_convert.c
 * @brief 换算实现 —— 纯 C，无任何 ESP-IDF 依赖，可在 host 上直接单测。
 */
#include "air_convert.h"

/* HJ 633-2012 PM2.5 24h 分段：{浓度下限, 浓度上限, IAQI下限, IAQI上限} */
static const struct { float c_lo, c_hi; int i_lo, i_hi; } k_pm25_bp[] = {
    {   0.0f,  35.0f,   0,  50 },
    {  35.0f,  75.0f,  50, 100 },
    {  75.0f, 115.0f, 100, 150 },
    { 115.0f, 150.0f, 150, 200 },
    { 150.0f, 250.0f, 200, 300 },
    { 250.0f, 350.0f, 300, 400 },
    { 350.0f, 500.0f, 400, 500 },
};

uint16_t air_pm25_to_aqi(float pm25_ugm3)
{
    if (pm25_ugm3 < 0.0f) pm25_ugm3 = 0.0f;
    if (pm25_ugm3 > 500.0f) return 500;      /* 爆表段封顶，不外推 */

    const int n = (int)(sizeof(k_pm25_bp) / sizeof(k_pm25_bp[0]));
    for (int i = 0; i < n; i++) {
        if (pm25_ugm3 <= k_pm25_bp[i].c_hi) {
            float c_lo = k_pm25_bp[i].c_lo, c_hi = k_pm25_bp[i].c_hi;
            float i_lo = (float)k_pm25_bp[i].i_lo, i_hi = (float)k_pm25_bp[i].i_hi;
            float aqi = (i_hi - i_lo) / (c_hi - c_lo) * (pm25_ugm3 - c_lo) + i_lo;
            return (uint16_t)(aqi + 0.5f);   /* 四舍五入 */
        }
    }
    return 500;
}

uint16_t air_clamp_aqi(uint16_t aqi)
{
    return aqi > 600 ? 600 : aqi;
}

float air_tvoc_ug_to_mg(float tvoc_ugm3)
{
    if (tvoc_ugm3 < 0.0f) tvoc_ugm3 = 0.0f;
    float mg = tvoc_ugm3 / 1000.0f;
    if (mg > 2.0f) mg = 2.0f;                /* ★官方 range [0,2]，超范围打坏云端读口 */
    /* 量化到 0.01 步长 */
    return (float)((int)(mg * 100.0f + 0.5f)) / 100.0f;
}

uint16_t air_clamp_co2(uint16_t co2_ppm)
{
    return co2_ppm > 8000 ? 8000 : co2_ppm;
}

float air_clamp_temp(float temp_c)
{
    if (temp_c < -30.0f) return -30.0f;
    if (temp_c > 100.0f) return 100.0f;
    return temp_c;
}

float air_clamp_hum(float hum_pct)
{
    if (hum_pct < 0.0f) return 0.0f;
    if (hum_pct > 100.0f) return 100.0f;
    return hum_pct;
}

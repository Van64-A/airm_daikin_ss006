/**
 * @file air_convert.c
 * @brief 换算实现 —— 纯 C，无任何 ESP-IDF 依赖，可在 host 上直接单测。
 */
#include <math.h>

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

/* ---------------- 温度/湿度板内自热补偿 ----------------
 * 依据原厂 ESPHome 配置 daikin-bry88ab151k.yaml 第 104-118 行：
 *     temperature: lambda: return x - temperatureoffset;   // 默认 6.0
 *     humidity:    lambda: return x * humiditymultiply;    // 默认 1.4, clamp 100
 *
 * 为什么需要：HDC1080 贴在板内，紧邻 ESP32 主控 + CM1106 + PM2005 + SGP30
 * 四个持续发热体，测到的是板内腔体温度，比环境高约 6℃。原厂就是这个原因加的补偿。
 *
 * 湿度为什么是"乘"而不是"减"：温度偏移后饱和水汽压变了，同一绝对含水量在
 * 两个温度下对应的 RH 之比 = Psat(T板内) / Psat(T环境)。用 Magnus 公式反算：
 *   offset=6 时（如 29.2℃→23.2℃）比值 ≈ 1.43，与原厂默认 1.4 一致。
 * 所以此处用基于 Magnus 公式的动态倍率，比写死 1.4 更普适（不同环境温度下自动适配），
 * 并用原厂 1.4 作为上限夹取，避免低温环境下倍率放大过头。
 */
static float sat_vapor_kpa(float t_c)
{
    /* Magnus-Tetens：es = 0.61078 * exp(17.27*t / (t + 237.3))  kPa */
    return 0.61078f * expf(17.27f * t_c / (t_c + 237.3f));
}

void air_compensate_th(float raw_temp_c, float raw_hum_pct,
                       float temp_offset, float hum_mult_max,
                       float *out_temp_c, float *out_hum_pct)
{
    float t_env = raw_temp_c - temp_offset;
    float h_env = raw_hum_pct;

    if (temp_offset > 0.0f && raw_hum_pct > 0.0f) {
        float es_board = sat_vapor_kpa(raw_temp_c);
        float es_env   = sat_vapor_kpa(t_env);
        if (es_env > 0.1f) {
            float mult = es_board / es_env;
            /* 上限夹取：原厂 1.4（offset=6、~23℃ 环境的实测最优值）。
             * 环境越冷，该倍率越大，但超过原厂上限就偏离标定，故夹住。 */
            if (hum_mult_max > 1.0f && mult > hum_mult_max) mult = hum_mult_max;
            if (mult < 1.0f) mult = 1.0f;
            h_env = raw_hum_pct * mult;
        }
    }

    *out_temp_c  = air_clamp_temp(t_env);
    *out_hum_pct = air_clamp_hum(h_env);
}

"""air_convert 逻辑回归测试（Python 镜像实现，与 C 代码逐行对应）。

覆盖：
  1. PM2.5 -> AQI 国标分段边界值（HJ 633-2012）
  2. TVOC ug/m3 -> mg/m3 换算 + [0,2] 夹取 + 0.01 量化
  3. CO2 / 温度 / 湿度 / AQI 夹取
  4. eid 公式核对（0x4000 | siid<<10 | piid-1000）
"""
import math

BP = [
    (0.0, 35.0, 0, 50),
    (35.0, 75.0, 50, 100),
    (75.0, 115.0, 100, 150),
    (115.0, 150.0, 150, 200),
    (150.0, 250.0, 200, 300),
    (250.0, 350.0, 300, 400),
    (350.0, 500.0, 400, 500),
]


def pm25_to_aqi(c):
    if c < 0:
        c = 0.0
    if c > 500:
        return 500
    for c_lo, c_hi, i_lo, i_hi in BP:
        if c <= c_hi:
            aqi = (i_hi - i_lo) / (c_hi - c_lo) * (c - c_lo) + i_lo
            return int(aqi + 0.5)
    return 500


def tvoc_ug_to_mg(ug):
    if ug < 0:
        ug = 0.0
    mg = ug / 1000.0
    if mg > 2.0:
        mg = 2.0
    return int(mg * 100.0 + 0.5) / 100.0


def clamp_aqi(a):
    return min(a, 600)


def clamp_co2(c):
    return min(c, 8000)


def clamp_temp(t):
    return max(-30.0, min(100.0, t))


def clamp_hum(h):
    return max(0.0, min(100.0, h))


fails = 0


def check(name, got, want):
    global fails
    ok = got == want
    if not ok:
        fails += 1
    print(f"{'PASS' if ok else 'FAIL'}  {name}: got={got} want={want}")


# --- AQI 分段边界 ---
check("aqi(0)", pm25_to_aqi(0), 0)
check("aqi(35)", pm25_to_aqi(35), 50)
check("aqi(75)", pm25_to_aqi(75), 100)
check("aqi(115)", pm25_to_aqi(115), 150)
check("aqi(150)", pm25_to_aqi(150), 200)
check("aqi(250)", pm25_to_aqi(250), 300)
check("aqi(350)", pm25_to_aqi(350), 400)
check("aqi(500)", pm25_to_aqi(500), 500)
check("aqi(600)=cap500", pm25_to_aqi(600), 500)
check("aqi(-5)=0", pm25_to_aqi(-5), 0)
# 段内插值: 55ug -> (100-50)/(75-35)*(55-35)+50 = 75
check("aqi(55)", pm25_to_aqi(55), 75)
# 12.5ug -> 50/35*12.5 = 17.857 -> 18
check("aqi(12.5)", pm25_to_aqi(12.5), 18)

# --- TVOC 换算 ---
check("tvoc(0ug)", tvoc_ug_to_mg(0), 0.0)
check("tvoc(220ug)", tvoc_ug_to_mg(220), 0.22)
check("tvoc(660ug)", tvoc_ug_to_mg(660), 0.66)
check("tvoc(2000ug)=2.0", tvoc_ug_to_mg(2000), 2.0)
check("tvoc(5000ug)=clamp2.0", tvoc_ug_to_mg(5000), 2.0)
check("tvoc(99999ug)=clamp2.0", tvoc_ug_to_mg(99999), 2.0)
check("tvoc(-100ug)=0", tvoc_ug_to_mg(-100), 0.0)
check("tvoc(1234ug)=1.23", tvoc_ug_to_mg(1234), 1.23)

# --- 夹取 ---
check("clamp_aqi(700)", clamp_aqi(700), 600)
check("clamp_co2(9000)", clamp_co2(9000), 8000)
check("clamp_temp(-40)", clamp_temp(-40), -30.0)
check("clamp_temp(120)", clamp_temp(120), 100.0)
check("clamp_hum(105)", clamp_hum(105), 100.0)

# --- eid 公式（与上游 airm_adv README 对照） ---
def eid(siid, piid):
    return 0x4000 | (siid << 10) | (piid - 1000)

check("eid temp 3.1001", hex(eid(3, 1001)), hex(0x4C01))
check("eid hum 3.1008", hex(eid(3, 1008)), hex(0x4C08))
check("eid aqi 3.1028", hex(eid(3, 1028)), hex(0x4C1C))
check("eid co2 3.1029", hex(eid(3, 1029)), hex(0x4C1D))
check("eid hcho 3.1030", hex(eid(3, 1030)), hex(0x4C1E))
check("eid tvoc 3.1031", hex(eid(3, 1031)), hex(0x4C1F))

print()
print("ALL PASS" if fails == 0 else f"{fails} FAILURES")
raise SystemExit(1 if fails else 0)

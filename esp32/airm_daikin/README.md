# airm_daikin —— 大金 BRY88AA151K 直刷「树色空气检测仪」固件

把大金空气传感器直接伪装成 **树色空气检测仪（BLE）**（`shuse.airm.ss006`，PID **0x6651**），
官方原版米家 App 添加绑定，数据经 **米家蓝牙网关** 上云，无需 Home Assistant、无需额外 ESP32。

合并自两个上游工程（仅供学习研究，禁止商用，见根目录 LICENSE / NOTICE.md）：

- [louliangsheng/daikin-air-sensor](https://github.com/louliangsheng/daikin-air-sensor) 的 `miot-t3pro`
  —— 大金经典 ESP32 骨架、HDC1080/CM1106 位敲驱动、SW1 按键
- [haohaozi328-arch/miot-ble-sdk](https://github.com/haohaozi328-arch/miot-ble-sdk) 的 `esp32/airm_adv`
  —— 树色档案、eid 表、气体长连发机制（2026-11-20 真机实测通过）
- SDK 核心取 miot-ble-sdk main 分支（比 miot-t3pro 内嵌副本新，含 u16 属性读写越界修复）

## 数据映射

| 板载传感器 | 接口/引脚 | 树色 spec 槽位 | 换算 |
|---|---|---|---|
| HDC1080 温度 | I2C 19/21 | 3.1001（0x4C01 f32） | 直读，云端步长 1 取整 |
| HDC1080 湿度 | I2C 19/21 | 3.1008（0x4C08 f32） | 直读，0~100% |
| CM1106 CO₂ | UART1 16/17 | 3.1029（0x4C1D u16） | 夹取 0~8000 ppm |
| PM2005/PM2105 | I2C 23/22（0x28） | 3.1028 AQI（0x4C1C u16） | ★HJ 633-2012 分段折算 AQI（树色无 PM2.5 槽位） |
| TGS2602 TVOC | ADC GPIO34 | 3.1031（0x4C1F f32） | µg/m³ ÷1000 → mg/m³，夹取 [0,2]，0.01 步长 |
| （无甲醛传感器） | — | 3.1030 默认不上报 | AA 版无甲醛模块；`REPORT_HCHO=1` 可开槽演示 |

PM2005（银色金属壳）与 PM2105（黑色塑料壳）读帧协议一致，一个驱动通吃。

## 编译（ESP-IDF v6.0+，目标经典 ESP32）

```
cd daikin-airm/esp32/airm_daikin
idf.py set-target esp32
idf.py build
```

Windows 下先执行 ESP-IDF 的 export.ps1 / export.bat 激活环境。
`sdkconfig.defaults` 已预设 esp32 目标、NimBLE、mbedTLS legacy（CCM/ECP/ECDH）、UART0 控制台。

## 烧录（首次必须整片擦除）

```
idf.py -p COMxx erase-flash
idf.py -p COMxx flash monitor
```

进 BOOT：短接板上 **GPIO0-GND** 焊盘后上电（LED 不亮即就绪），
USB-TTL 接 RXD/TXD/GND（不通就对调 RX/TX），波特率 115200。
旧 NVS 身份会让米家添加列表过滤掉设备，所以首刷必须 erase-flash。

## 米家添加

1. 米家 App → 右上角 **+** → 添加设备，等待 **SS006 / 树色空气检测仪（BLE）**
2. 点它 → 短按 SW1（或短接一下 GPIO0-GND）触发配对唤醒窗口
3. 绑定成功串口出现 `identity saved` → `bind state -> 1` → `session established`
4. 设备页显示 温度/湿度/AQI/CO₂/TVOC；甲醛项无数据（AA 版无传感器，属预期）
5. 关掉手机蓝牙后数值仍更新 = 走网关广播。**需要一台米家蓝牙网关**（小爱音箱/中枢等）

若删设备后扫不到：先在 App 删除云端旧设备（MAC 去重），再串口 `factory` 重绑。

## 串口命令（115200）

| 命令 | 作用 |
|---|---|
| `info` | 状态 + 当前各值 + 原始 PM2.5 |
| `factory` | 擦 NVS 恢复出厂 |
| `fire 0-5` | 手动触发槽位事件帧（0温 1湿 2AQI 3TVOC 4CO2 5甲醛） |
| `temp 25.5` / `hum 55` / `aqi 42` / `co2 650` | 手动改值并触发上报 |
| `tvoc 0.22` | ★单位 mg/m³，自动夹取 [0,2] |
| `hcho 0.08` | 演示甲醛槽（默认 beacon 不轮播该槽，fire 5 单发） |
| `sim 1` / `sim 0` | 1=忽略板载传感器保留串口值（调试）；0=恢复真实读数 |

## 已知行为与硬约束（上游真机实测）

- **TVOC 值必须 ∈[0,2] mg/m³**：超范围云端报 -704220043 并打坏读口，
  本固件已在换算层强制夹取，正常不会触发
- TVOC 落库延迟约 2~3 分钟：变化 ≥0.05 mg/m³ 或距上次 ≥10 分钟时，
  自动进入 180 帧 ×400ms 长连发 + 45s 间隔补发 5 轮（照搬上游机制）
- CO₂ 上电预热约 3 分钟，期间固定 550 ppm；TGS2602 预热约 40s 内不发布
- 温度云端按步长 1 取整（25.6 → 26），直连页可看 0.1 精度
- 历史曲线需跨整点后出现（云端按小时聚合）；智能场景联动约 10 分钟延时（树色真机同样如此）
- **GPIO34 共脚**：SW1 按键与 TVOC ADC 同脚（原 ESPHome yaml 即如此）。
  固件用「数字电平 + ADC 电压偏离空闲 >0.6V」双通道检测按键，
  被判为按键的 ADC 采样自动丢弃，不污染 TVOC 基线。
  若你的板子按键无反应，用串口 `fire` 系列命令同样能完成绑定演示；
  配对唤醒窗口也可由 App 添加流程直接触发（ADV_CONN_ALWAYS=1 平时可连接）。

## 与 miot-t3pro 路线的取舍

| | miot-t3pro（3 Pro 档案） | 本工程（树色档案） |
|---|---|---|
| 米家显示 | 温/湿/CO₂ | 温/湿/CO₂/AQI/TVOC |
| PM2.5 | 丢弃 | 折算 AQI 显示 |
| TVOC | 丢弃 | mg/m³ 显示（半导体传感器，趋势参考） |
| 甲醛 | 无槽位 | 槽位存在但 AA 版无数据 |

## 测试

`test/test_air_convert.py`：AQI 分段边界、TVOC 换算夹取、eid 公式共 31 项回归，
`python test/test_air_convert.py` 全部通过（本机无 xtensa 工具链，固件本体需在
ESP-IDF 环境编译验证）。

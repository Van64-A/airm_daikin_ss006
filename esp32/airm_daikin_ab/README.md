# airm_daikin_ab —— 大金 BRY88AB151K（AB 版）直刷「树色空气检测仪」固件

把 **AB 版**大金空气传感器伪装成 **树色空气检测仪（BLE）**（`shuse.airm.ss006`，PID **0x6651**），
官方原版米家 App 添加绑定，数据经 **米家蓝牙网关** 上云。

> ⚠️ **与 AA 版（`../airm_daikin/`）硬件不同，固件不能混刷。** 差异见下表。

## 与 AA 版的硬件差异

| 项目 | AA 版（BRY88AA151K） | AB 版（BRY88AB151K，本工程） |
|---|---|---|
| HDC1080 温湿度 | I2C 23/22 | **I2C th_bus 19/21** |
| SGP30 TVOC | 无（用 TGS2602 模拟量 ADC GPIO34） | **数字 SGP30，I2C 0x58 @ th_bus** |
| PM2005 / PM2105 | I2C 23/22 | I2C pm25_bus 23/22（相同） |
| CM1106 CO₂ | UART1 TX17/RX16 | UART1 TX17/RX16（相同） |
| 甲醛 | 无 | **ZE08-CH2O，UART2 TX=18 RX=5**（可选模块 BRY88HA111） |
| RESET 面板键 | GPIO19 | **GPIO34**（输入专用脚，无内部上拉） |
| I2C 总线数 | 1 条 | **2 条**（th_bus / pm25_bus 独立） |

⚠️ 两个引脚陷阱：

- **GPIO19 在 AB 版是 I2C SDA**，绝不能再配成按键上拉输入
- **GPIO34/35/36/39 是 ESP32 输入专用脚**，没有内部上拉，按键依赖板载外部上拉。
  若启动日志打印 `idle level=0`，说明键被按住或外部上拉缺失

## 数据映射

| 板载传感器 | 接口/引脚 | 树色 spec 槽位 | 换算 |
|---|---|---|---|
| HDC1080 温度 | I2C 19/21（0x40） | 3.1001（0x4C01 f32） | **减去板内自热偏移**，见下文 |
| HDC1080 湿度 | I2C 19/21（0x40） | 3.1008（0x4C08 f32） | **乘 Magnus 动态倍率**，见下文 |
| CM1106 CO₂ | UART1 17/16 | 3.1029（0x4C1D u16） | 夹取 0~8000 ppm |
| PM2005/PM2105 | I2C 23/22（0x28） | 3.1028 AQI（0x4C1C u16） | ★HJ 633-2012 分段折算 AQI |
| SGP30 TVOC | I2C 19/21（0x58） | 3.1031（0x4C1F f32） | ppb×3 → µg/m³ ÷1000 → mg/m³，夹取 [0,2] |
| ZE08-CH2O 甲醛 | UART2 18/5 | 3.1030（0x4C1E f32） | µg/m³ ÷1000 → mg/m³，夹取 [0,2] |

eid 公式：`eid = 0x4000 | (siid << 10) | (piid - 1000)`

## ★温度补偿：为什么读数是"板内温度"

HDC1080 贴在板内，四周紧邻 **ESP32 主控 + CM1106 + PM2005 + SGP30** 四个持续发热体，
它测到的是**板内腔体温度**，比环境温度高 4~6℃。

原厂 ESPHome 配置（`daikin-bry88ab151k.yaml` 第 104-118 行）本来就有两层补偿：

```yaml
temperature:
  filters: [lambda: return x - id(temperatureoffset).state]   # 默认 6.0
humidity:
  filters: [lambda: return x * id(humiditymultiply).state]    # 默认 1.4
```

本固件实现了同样的机制，但**默认参数重新标定过**：

### 温度：`env = raw - toff`，默认 `toff = 4.2℃`

原厂取 6.0 是因为它跑 **ESPHome + WiFi + Web 服务器**，WiFi 射频持续收发，板内温升大。
本固件只跑 **BLE 广播**（500ms 一帧、几十字节），射频占空比低一个量级，板内温升明显更小。
实测：原始 29.6℃ 时环境约 25.4℃ → `toff = 4.2`。

### 湿度：`env = raw × (Psat(T板内) / Psat(T环境))`

温度修正后饱和水汽压变了，但**同一团空气的绝对含水量不变**，所以 RH 必须跟着放大：

```
倍率 = Psat(raw) / Psat(env)          Magnus-Tetens
Psat(t) = 0.61078 × exp(17.27×t/(t+237.3))   [kPa]
```

用原厂 1.4 作为倍率上限夹取。验证守恒（实测）：

| | 温度 | RH | 绝对含水量 |
|---|---|---|---|
| 板内原始 | 29.6℃ | 53% | 15.70 g/m³ |
| 补偿后 | 25.4℃ | 68% | 15.95 g/m³ |

差 1.3%（取整误差内）→ 换算数学正确，不是随意放大。

### 现场校准

详见 [`../../docs/温湿度校准说明.md`](../../docs/温湿度校准说明.md)。要点：

```
raw          读原始值，打印补偿前后对照
toff 4.8     改温度偏移（按 raw − 参考温度计读数 算）
hmul 1.15    改湿度倍率上限（仅在需要压低湿度时用）
```

**改参数立即生效并存入 NVS，不需要重烧固件。**
注意：上电后需等约 10 分钟热平衡，否则原始值还在爬升，算出的偏移是错的。

## 编译（ESP-IDF v6.0+，目标经典 ESP32）

```bash
cd esp32/airm_daikin_ab
idf.py set-target esp32
idf.py build
```

`sdkconfig.defaults` 已预设 esp32 目标、NimBLE、mbedTLS legacy（CCM/ECP/ECDH）、UART0 控制台。
产物 `build/airm_daikin_ab.bin` 约 591 KB，app 分区余 44%。

## 烧录

首次（分区表可能不同，必须全量写入）：

```bash
idf.py -p COMxx erase-flash
idf.py -p COMxx flash monitor
```

已刷过本系列固件（bootloader / 分区表已就位）时，只写 app：

```bash
python -m esptool --chip esp32 -p COMxx -b 115200 \
  --before no-reset --after no-reset write-flash 0x10000 airm_daikin_ab.bin
```

**进 BOOT 的正确顺序**（本板不接 RTS 复位线，软件复位无效）：

1. 断电
2. 短接 GPIO0 与 GND 焊盘，**保持短接**
3. 上电（LED 不亮即就绪）

关键：**GPIO0 必须在上电那一刻已为低**。顺序错了会出现「假 BOOT」——
esptool 报 `No serial data received`，而板子其实在正常运行固件。

烧完必须**手动断电重启**（`--after no-reset` 不会自动重启）。

## 米家添加

1. 米家 App → 右上角 **+** → 添加设备，等待 **SS006 / 树色空气检测仪（BLE）**
2. 点它，绑定成功后串口打印 `identity saved` → `bind state -> 1`
3. 设备页显示 温度 / 湿度 / AQI / CO₂ / TVOC / 甲醛
4. 关掉手机蓝牙后数值仍更新 = 走网关广播（**需要一台米家蓝牙网关**）

### 关于「未连接蓝牙网关」

这是米家 App 常见的 **UI 滞后**，不一定代表数据没上传。
处理：**拔掉网关电源 10 秒再插回 + 米家 App 完全退出重开**。

另一个容易忽略的点：**手机蓝牙连着设备时，设备会停播广播**，网关就收不到数据。
验证网关路径时请关掉手机蓝牙，等 5~10 分钟。

## 串口命令（115200）

| 命令 | 作用 |
|---|---|
| `info` | 状态 + 全部读数 + 原始值 + 当前补偿参数 + `fcnt` 计数器 |
| `raw` | 读 HDC1080 原始值，打印补偿前后对照 |
| `toff 4.8` | 设温度偏移（0~15.0℃，存 NVS） |
| `hmul 1.40` | 设湿度倍率上限（1.00~2.00，存 NVS） |
| `scan` | 运行期重扫两条 I2C 总线（传感器热插拔后） |
| `fire 0-5` | 手动触发槽位事件帧（0温 1湿 2AQI 3TVOC 4CO2 5甲醛） |
| `temp` / `hum` / `aqi` / `co2` / `tvoc` / `hcho` | 手动改值并触发上报（`tvoc`/`hcho` 单位 mg/m³） |
| `sim 1` / `sim 0` | 1=忽略板载传感器用串口值调试；0=恢复真实读数 |
| `frame` | 打印当前广播帧 hex + 解密参数（诊断网关路径用） |
| `bindkey` | 打印 beacon 解密密钥（仅供本机复现验证，勿外传） |
| `factory` | 擦 NVS 恢复出厂（会清掉绑定身份，需重新绑定） |

## 已知行为与硬约束

- **TVOC / 甲醛值必须 ∈[0,2] mg/m³**：超范围云端报 `-704220043` 并**打坏该属性的读口**，
  之后必须再发合法值才恢复。固件已在换算层强制夹取
- **气体（TVOC / 甲醛）落库延迟约 2~3 分钟**：变化超阈值或距上次超 10 分钟时，
  进入 180 帧 ×400ms 长连发 + 45s 间隔补发 5 轮。这是米家对气体属性的要求，
  逐帧交替半密度进不去
- **CO₂ 上电预热约 3 分钟**，期间固定 550 ppm（不是传感器坏了）
- **SGP30 TVOC 基线需 12~24 小时**才稳定，刚上电 TVOC=0 属正常
- 温度云端按步长 1 取整（25.4 → 25），直连页可看 0.1 精度
- 历史曲线需**跨整点**后才出现（云端按小时聚合）
- 唤醒窗口：每次属性变化会开 120 秒密集广播（30~50ms），
  这是网关捕获设备的关键；广播间隔绑定时 100~150ms（本板持续供电，不用电池设备的省电参数）
- **`frame_cnt` 必须单调递增，回退会被网关当重放丢掉**：网关看的是完整 32 位，
  帧里只有低 8 位明文，高 24 位在 AES-CCM 密文段里。气体长连发一次 900 帧，
  若中途拔电，NVS 里存的值会远小于实际已发值，复位后要重发几百帧才追得上，
  期间云端**看起来像死机**（数据一直不更新）。v8 起每次上电 `+3600` 兜住这个坑，
  启动日志会打印 `frame_cnt: nvs=A -> boot B (+3600)`，`info` 里的 `fcnt` 应持续增大。
  若你自行改代码，别把这个跳跃去掉

## 测试

`../../test/test_air_convert.py`：AQI 分段边界、TVOC 换算夹取、eid 公式、温湿度夹取，
`python test/test_air_convert.py` 全部通过。

## 上游与许可

- 硬件骨架与位敲 I2C/UART 驱动参考
  [louliangsheng/daikin-air-sensor](https://github.com/louliangsheng/daikin-air-sensor)
- 树色档案、eid 表、气体长连发机制参考
  [haohaozi328-arch/miot-ble-sdk](https://github.com/haohaozi328-arch/miot-ble-sdk) 的 `esp32/airm_adv`
- 协议栈取仓库根 `src/` `include/` `port/`

**仅供学习研究，禁止商用。** 见根目录 [LICENSE](../../LICENSE) 与 [NOTICE.md](../../NOTICE.md)。

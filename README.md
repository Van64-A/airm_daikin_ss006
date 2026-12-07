# daikin-airm

把**大金空气传感器**（BRY88AA151K / BRY88AB151K）直接刷成**树色空气检测仪（BLE）**，
用官方原版米家 App 添加绑定，数据经**米家蓝牙网关**上云。

不需要 Home Assistant，不需要额外 ESP32，不需要改 App。

> **仅供学习研究，禁止商用。** 详见 [LICENSE](LICENSE) 与 [NOTICE.md](NOTICE.md)。

---

## 这是什么

大金这几块空气传感器板上装了不错的传感器（温湿度、CO₂、PM2.5、TVOC，AB 版还能加甲醛），
但原厂固件要配 WiFi + Home Assistant 才好用。

本项目把板子刷成米家生态里的「树色空气检测仪」（`shuse.airm.ss006`，PID `0x6651`），
走 **MiBeacon V5 加密广播 → 米家蓝牙网关 → 云端**，
米家里直接出温湿度、AQI、CO₂、TVOC、甲醛。

实测接近原厂体验：设备页实时出数，历史曲线正常，能建自动化。

## 支持哪块板子

| 板子 | 工程 | 传感器 | 甲醛 |
|---|---|---|---|
| **BRY88AA151K**（AA 版） | [`esp32/airm_daikin/`](esp32/airm_daikin/) | HDC1080 温湿度、CM1106 CO₂、PM2005/2105、TGS2602 TVOC | 无 |
| **BRY88AB151K**（AB 版） | [`esp32/airm_daikin_ab/`](esp32/airm_daikin_ab/) | HDC1080 温湿度、CM1106 CO₂、PM2005/2105、**SGP30** TVOC | **支持** ZE08-CH2O |

> ⚠️ **两个固件不能混刷**，硬件引脚和传感器型号都不同。差异详见各工程 README。

## 快速开始

### 1. 选工程编译

```bash
# AA 版
cd esp32/airm_daikin      && idf.py set-target esp32 && idf.py build

# AB 版
cd esp32/airm_daikin_ab   && idf.py set-target esp32 && idf.py build
```

要求 ESP-IDF **v6.0+**，目标经典 ESP32（不是 C3/S3）。
`sdkconfig.defaults` 已预设 NimBLE、mbedTLS legacy（CCM/ECP/ECDH）、UART0 控制台。

### 2. 烧录

```bash
idf.py -p COMxx erase-flash
idf.py -p COMxx flash monitor
```

**进 BOOT 的正确顺序**（本板不接 RTS，软件复位无效）：

> 断电 → 短接 GPIO0-GND 焊盘并**保持** → 上电（LED 不亮即就绪）

关键：**GPIO0 必须在上电那一刻已为低**。顺序错了会「假 BOOT」——
esptool 报 `No serial data received`，但板子其实在正常跑固件。

详见 [`docs/烧录说明.md`](docs/烧录说明.md)。

### 3. 米家添加

米家 App → **+** → 添加设备 → 等待 **SS006 / 树色空气检测仪（BLE）** → 点它。

绑定成功后串口打印 `identity saved` → `bind state -> 1`。

> 数据走网关广播，**需要一台米家蓝牙网关**（小爱音箱 / 智能插座网关版 / 中枢网关等）。
> 关掉手机蓝牙后数值仍在更新 = 网关路径通了。

## 预编译固件

如果你只想刷、不想编译，[`firmware/`](firmware/) 下有现成 bin：

| 目录 | 内容 |
|---|---|
| [`firmware/airm_aa/`](firmware/airm_aa/) | AA 版 app + bootloader + 分区表 |
| [`firmware/airm_ab/`](firmware/airm_ab/) | AB 版 app + bootloader + 分区表 |

已刷过本系列固件的板子，只需写 app 区（`0x10000`），不用重写引导。

> 固件由维护者在本机 `idf.py build` 构建产出，非小米官方发布。
> 刷机有变砖风险，请自行评估。

## 两个关键细节（踩过的坑）

### 温度为什么会偏高

HDC1080 贴在板内，紧邻 ESP32、CM1106、PM2005、SGP30 四个热源，测的是**板内腔体温度**，
比环境高 4~6℃。

原厂 ESPHome 配置里本来就有补偿，本项目实现了同样机制并**重新标定**：

- 温度：`env = raw - toff`，默认 `toff = 4.2℃`
  （原厂 6.0 是 WiFi 场景标定；本固件只跑 BLE，射频占空比低一个量级，温升更小）
- 湿度：`env = raw × (Psat(raw)/Psat(env))`，用 Magnus 公式动态算
  （温度降了饱和水汽压就变，同一团空气的**绝对含水量守恒**，RH 必须跟着放大）

参数可现场调，不需要重烧：

```
raw        读原始值看补偿前后对照
toff 4.8   改温度偏移
hmul 1.40  改湿度倍率上限
```

完整方法（含参考表、含水量守恒验算、9 条 FAQ）见
[`docs/温湿度校准说明.md`](docs/温湿度校准说明.md)。

### 「未连接蓝牙网关」怎么办

这多半是**米家 App 的 UI 滞后**，不代表数据没上传。

1. **拔掉网关电源 10 秒再插回**
2. **米家 App 完全退出**（后台也清掉）重开
3. 保持手机蓝牙关闭，等 5~10 分钟

还有一个容易忽略的点：**手机蓝牙连着设备时，设备会停播广播**，网关收不到数据。
验证网关路径时，请把手机蓝牙关掉。

## 目录结构

```
.
├── src/                     miot-ble-sdk 协议栈核心（认证 / 广播 / spec / 加密）
├── include/miot_ble/        协议栈头文件
├── port/esp32/              ESP32 移植层（mbedTLS CCM / ECDH）
├── esp32/
│   ├── airm_daikin/         AA 版工程
│   └── airm_daikin_ab/      AB 版工程
├── firmware/
│   ├── airm_aa/             AA 版预编译固件
│   └── airm_ab/             AB 版预编译固件
├── docs/
│   ├── 烧录说明.md           接线、进 BOOT、验收点
│   ├── 温湿度校准说明.md      ★板内自热补偿的完整标定方法
│   └── 版本记录.md           每版改了什么、验收数据
├── test/test_air_convert.py AQI / TVOC / eid 换算回归测试
├── LICENSE                  非商业许可
└── NOTICE.md                使用边界声明
```

## 测试

```bash
python test/test_air_convert.py     # ALL PASS
```

覆盖 PM2.5→AQI 国标分段边界、TVOC 单位换算与夹取、eid 公式、温湿度夹取。

## 技术要点

- **MiBeacon V5 加密广播**：AES-CCM，nonce = `mac(LSB序) + pid + fcnt(4B)`，AAD=`0x11`，tag 4 字节
- **eid 公式**：`0x4000 | (siid << 10) | (piid - 1000)`，
  树色六属性 `0x4C01/0x4C08/0x4C1C/0x4C1D/0x4C1E/0x4C1F`
- **唤醒窗口**：属性变化时开 120 秒密集广播（30~50ms），FC 标志位置 `0x5B`。
  网关靠这个窗口捕获设备，缺了它设备只在慢速广播，米家会一直「未连接蓝牙网关」
- **气体长连发**：TVOC/甲醛必须满密度单槽连发（180 帧×400ms）+ 45s 补发，
  且值 ∈[0,2]，超范围会打坏云端读口
- **位敲 I2C**：读 ACK 前必须在释放 SDA 后多等一个半周期（上拉充电建立时间），
  否则 HDC1080 能读而 SGP30 永远 NACK

## 已知边界

- TVOC / 甲醛落库有 2~3 分钟延迟（米家对气体属性的机制，不是 bug）
- SGP30 TVOC 基线需 12~24 小时才稳定，刚上电为 0 属正常
- CO₂ 上电预热约 3 分钟，期间固定 550 ppm
- 历史曲线需跨整点才出现（云端按小时聚合）
- 智能场景联动约 10 分钟延时（树色真机同样如此）
- 未做安全加固：无安全启动、无密钥保护、无防重放。不可用于安全相关场景

## 致谢与上游

- [louliangsheng/daikin-air-sensor](https://github.com/louliangsheng/daikin-air-sensor)
  —— 大金板硬件定义、ESPHome 配置、位敲驱动参考
- [haohaozi328-arch/miot-ble-sdk](https://github.com/haohaozi328-arch/miot-ble-sdk)
  —— miot BLE 协议栈、树色 ss006 档案与真机验证记录

本项目是两个上游的合并、硬件适配与工程化，加上温度补偿、网关诊断等实测修正。

## 声明

本项目是**独立的第三方研究项目**，与小米集团、大金工业**没有任何关系**，
未获其授权、许可、赞助或背书。`MIoT`、`米家`、`Xiaomi`、`Daikin` 等名称与标识
是其各自权利人的商标，本项目仅在描述性意义上使用。

在**你自己拥有或合法控制的设备**上学习研究使用。请勿用于接入他人账号、
冒充在售产品、绕过认证或任何商业用途。完整条款见 [NOTICE.md](NOTICE.md)。
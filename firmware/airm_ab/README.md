# AB 版预编译固件（BRY88AB151K）

树色空气检测仪 SS006（PID `0x6651`）固件，对应工程 [`../../esp32/airm_daikin_ab/`](../../esp32/airm_daikin_ab/)。

## 文件

| 文件 | 大小 | 说明 |
|---|---|---|
| `airm_daikin_ab.bin` | 591,856 B | 应用固件（v8），写入 `0x10000` |
| `bootloader.bin` | 25,904 B | 二级引导，写入 `0x1000`（首次才需要） |
| `partition-table.bin` | 3,072 B | 分区表，写入 `0x8000`（首次才需要） |

当前版本 **v8**，MD5 `3531e8eec7087b37c5f0897826b563b6`

## 烧录

### 首次（从原厂 ESPHome 或其它固件切过来）

分区表布局可能不同，**必须全量写入**并先擦除：

```bash
python -m esptool --chip esp32 -p COMxx -b 115200 \
  --before no-reset --after no-reset erase-flash

python -m esptool --chip esp32 -p COMxx -b 115200 \
  --before no-reset --after no-reset write-flash \
  0x1000  bootloader.bin \
  0x8000  partition-table.bin \
  0x10000 airm_daikin_ab.bin
```

### 已刷过本系列固件（升级）

只写 app 区即可，不用重写引导，**也不会丢已绑定的身份**：

```bash
python -m esptool --chip esp32 -p COMxx -b 115200 \
  --before no-reset --after no-reset write-flash 0x10000 airm_daikin_ab.bin
```

## 进 BOOT

本板**不接 RTS 复位线**，esptool 无法用软件方式复位进下载模式，必须手动：

1. 断电
2. 短接 GPIO0 与 GND 焊盘，**保持短接**
3. 上电（LED 不亮即就绪）

关键：**GPIO0 必须在上电那一刻已为低**。顺序错了会出现「假 BOOT」——
esptool 报 `No serial data received`，而板子其实在正常运行固件。

## 烧完必须手动重启

上面命令用了 `--after no-reset`（因为本板复位线不通），所以烧完**板子停在
bootloader，不会自己跑新固件**。

请：**断电 → 解除 GPIO0-GND 短接 → 重新上电**。

## 启动验收点

串口 115200 打开，正常应看到：

```
fw=v8 (...) PID=0x6651 MAC XX:XX:XX:XX:XX:XX bound=...
frame_cnt: nvs=33 -> boot 3633 (+3600)    ← v8 计数器防回退
bb th_bus 19/21: 2 dev 0x40 0x58          ← HDC1080 + SGP30 都在
bb pm25_bus 23/22: 1 dev 0x28             ← PM2005/2105 在
probe: hdc1080@19/21=ACK sgp30@19/21=ACK pm@23/22=ACK
sgp30 init_air_quality rc=0, ready in 15s
sensor: 25.4C 68% [raw 29.6C 53% off=4.2C x1.40] CO2=... PM2.5=... AQI=...
```

关键看 `[raw ... off=4.2C]` —— 这是温度补偿在工作。若补偿后温度与你的温度计
仍有偏差，按 [`../../docs/温湿度校准说明.md`](../../docs/温湿度校准说明.md) 校准，
改参数即可，**不用重烧固件**。

## 注意

- 固件由维护者本机 `idf.py build` 构建（ESP-IDF v6.1.1），非官方发布
- 刷机有风险，请自行评估；**仅限学习研究，禁止商用**
- 详见仓库根 [LICENSE](../../LICENSE) 与 [NOTICE.md](../../NOTICE.md)
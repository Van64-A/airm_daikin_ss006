# AA 版预编译固件（BRY88AA151K）

树色空气检测仪 SS006（PID `0x6651`）固件，对应工程 [`../../esp32/airm_daikin/`](../../esp32/airm_daikin/)。

## 文件

| 文件 | 大小 | 说明 |
|---|---|---|
| `airm_daikin.bin` | 610,064 B | 应用固件，写入 `0x10000` |
| `bootloader.bin` | 25,904 B | 二级引导，写入 `0x1000`（首次才需要） |
| `partition-table.bin` | 3,072 B | 分区表，写入 `0x8000`（首次才需要） |

MD5 `73c9b433b649229e72d3b0ec24e7473d`

> 本 bin 编译于 2026-12-03，早于 AB 版的温度补偿（v6/v7）改进。
> AA 版用的是 TGS2602 模拟量 TVOC，硬件结构不同，未加板内自热补偿。
> 如需对应特性的 AA 版固件，请从源码自行构建并参考
> [`../../docs/温湿度校准说明.md`](../../docs/温湿度校准说明.md) 的标定方法。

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
  0x10000 airm_daikin.bin
```

### 已刷过本系列固件（升级）

```bash
python -m esptool --chip esp32 -p COMxx -b 115200 \
  --before no-reset --after no-reset write-flash 0x10000 airm_daikin.bin
```

## 进 BOOT

本板**不接 RTS 复位线**，必须手动：

1. 断电
2. 短接 GPIO0 与 GND 焊盘，**保持短接**
3. 上电（LED 不亮即就绪）

关键：**GPIO0 必须在上电那一刻已为低**。顺序错了会「假 BOOT」——
esptool 报 `No serial data received`，而板子其实在正常运行固件。

## 烧完必须手动重启

命令用了 `--after no-reset`，烧完板子停在 bootloader。
请：**断电 → 解除短接 → 重新上电**。

## 启动验收点

```
fw=... PID=0x6651 MAC XX:XX:XX:XX:XX:XX bound=...
bb 23/22: 2 dev 0x28 0x40                 ← PM2005 + HDC1080（AA 版同挂一条总线）
probe: hdc1080=ACK pm=ACK
sensor: 25.4C 55% CO2=... PM2.5=... AQI=... TVOC=...
```

AA 版 HDC1080 与 PM2005 **共用 I2C 23/22 一条总线**（AB 版是两条独立总线），
这是两者最主要的驱动差异。

## 注意

- 固件由维护者本机 `idf.py build` 构建（ESP-IDF v6.1.1），非官方发布
- 刷机有风险，请自行评估；**仅限学习研究，禁止商用**
- 详见仓库根 [LICENSE](../../LICENSE) 与 [NOTICE.md](../../NOTICE.md)
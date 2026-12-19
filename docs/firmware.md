# ESP32-H2 + ADS1292R 系统集成工程

> **项目用途：** 在 ESP32-H2 上验证 ADS1292R 的 SPI 配置、连续采样和原始 ECG 数据输出；ECG/呼吸滤波、R 波检测和显示由独立 PC 工具完成。
>
> **寄存器参数查询：** 第 6 节只记录 TI 的寄存器定义和编码。固件当前值以 `firmware/main/ads1292r_driver.c` 为准。

## 目录

- [1. 项目定位与当前状态](#1-项目定位与当前状态)
- [2. 快速开始](#2-快速开始)
- [3. 硬件接口与引脚](#3-硬件接口与引脚)
- [4. 固件结构与初始化流程](#4-固件结构与初始化流程)
- [5. SPI、采样与串口协议](#5-spi采样与串口协议)
- [6. ADS1292R 寄存器配置](#6-ads1292r-寄存器配置)
- [7. 故障诊断](#7-故障诊断)
- [8. 工程文件](#8-工程文件)
- [9. 当前集成验收与后续计划](#9-当前集成验收与后续计划)

---

## 1. 项目定位与当前状态

### 1.1 当前目标

本工程当前默认构建 ADS1292R ECG/呼吸 + BLE + 电池 ADC + BMI270 集成固件：

1. ESP32-H2 负责 ADS1292R SPI 采集、导联状态和 ADC 使用幅度统计；
2. 固件通过 BLE 二进制协议输出 ECG、呼吸、状态、电池和 BMI270 数据；
3. PC 端接收器默认打开 UI，完成高通、R 波/呼吸峰、HR/呼吸率和 HRV 分析；
4. 集成 BMI270 和电池 ADC 等辅助模块；
5. 集成固件支持 GPIO9 低电平锁定关机：关闭采集、传感器与 BLE，进入无唤醒源深度睡眠，仅复位或重新上电恢复。

### 1.2 当前状态概览

| 项目 | 状态 | 说明 |
|---|---|---|
| ESP32-H2 GPIO、SPI 初始化 | 已完成 | 使用 SPI2_HOST，手动控制 CS |
| ADS1292R 硬件/软件复位 | 已完成 | 初始化前保持 START 低电平 |
| ID 读取与校验 | 已完成 | 已识别目标 ADS1292R 器件 |
| 配置寄存器写入与回读 | 已完成 | `CONFIG1`～`GPIO` 连续写入并逐项回读 |
| RDATAC 连续模式 | 已配置，待集成实测 | 硬件 START 始终保持低；GPIO11 ISR 准备好后发送 SPI START |
| 原始数据采集 | 已实现，正在排查 DRDY | GPIO11 下降沿通知 ECG 任务读取 9 字节帧，USB 输出独立诊断统计 |
| PC 数据接口 | 已实现 | BLE 二进制数据由 `pc/ecg_ble_rx.py` 接收；USB 默认只输出日志 |
| 连续无丢样/实际采样率 | 待实测 | 需统计 PC 实收帧数、时间戳间隔，必要时用示波器或逻辑分析仪确认 |
| BMI270、ADC 和信号处理 | 已集成 | BMI270 25 Hz 原始数据、电池 5 s 状态和 PC 端处理已接入 |
| GPIO9 锁定关机 | 已实现，待实板功耗验证 | 持续 LOW 消抖 60 ms，ADS PWDN 保持 LOW，BMI270 suspend，BLE/ADC 关闭，无自动唤醒 |

早期独立 ADS 采集有连续输出记录；当前整合版日志中 ADS ID / 寄存器回读正常、BMI270 IRQ 正常，但 ADS DRDY 尚无有效采集记录。新增诊断代码仍需烧录验证，不能据寄存器通信成功判定整合版连续转换已经通过。

### 1.3 范围边界

完整的固件初始化和采集顺序统一记录在第 4.2 节，本节列出集成镜像的辅助模块和 PC 端处理：

- PC 工具 `pc/ecg_ble_rx.py` 的处理参数必须与固件实际采样率保持一致；
- BMI270 初始化、25 Hz 原始 IMU 输出和温度回传；
- GPIO2 电池 ADC 每 5 秒采样，合并状态包每秒携带最近一次电压；
- WS2812/LED 状态指示；
- PC 端高通、R 波/呼吸峰、HR/呼吸率和 HRV 分析。

> **判断边界：** 读取 ID、完成寄存器回读只说明 SPI 寄存器通信正常；是否持续转换，仍需观察 DRDY、原始帧和 PC 端接收统计。
---

## 2. 快速开始

### 2.1 环境与目标

- 目标芯片：`esp32h2`，板载 4 MB Flash；固件默认 CPU 频率为 96 MHz。
- 使用 ESP-IDF v6.0.1，先从 ESP-IDF 终端加载工具环境。
- 控制台：USB Serial/JTAG。

### 2.2 编译

从仓库根目录执行，只编译，不烧录：

```powershell
idf.py -C firmware build
```

默认配置来自 `firmware/sdkconfig.defaults`，输出在 `firmware/build/`。若要重新应用默认配置，移走本地 `firmware/sdkconfig` 后再运行构建。

### 2.3 烧录与监视

`COMx` 用设备管理器中实际枚举的 USB Serial/JTAG 端口替换：

```powershell
idf.py -C firmware -p COMx flash monitor
```

### 2.4 合并镜像与网页烧录

仓库根目录下的 `firmware/ECG-H2_firmware_merged.bin` 是 ESP-IDF 根据当前 bootloader、分区表和应用生成的完整 RAW 镜像，地址布局从 `0x0` 开始。构建或固件变更后，用以下命令重新生成：

```powershell
idf.py -C firmware build
idf.py -C firmware merge-bin -o ../ECG-H2_firmware_merged.bin -f raw 0x0 build/bootloader/bootloader.bin 0x8000 build/partition_table/partition-table.bin 0x10000 build/ads1292r_esp_h2.bin
```

使用 [WelinkLab Flasher](https://flasher.welinklab.com/) 烧录：

1. 用 USB 连接 ESP32-H2，并关闭占用该串口的串口监视器。
2. 在网页连接设备，选择 `ESP32-H2` 芯片和对应的串口。
3. 添加 `firmware/ECG-H2_firmware_merged.bin`，将烧录地址设为 `0x0`。
4. 开始烧录，等待网页报告完成后复位开发板。

这是合并镜像，文件只需添加一次并从 `0x0` 写入；不要把它当作单独的应用镜像写到 `0x10000`。若网页无法连接设备，可改用 ESP-IDF 命令 `idf.py -C firmware -p COMx flash monitor`。

### 2.5 构建 Windows 电脑端 EXE

在仓库根目录使用 Python 3.10 或更新版本：

```powershell
python -m venv pc/.venv
pc/.venv/Scripts/python.exe -m pip install -r pc/requirements-ecg.txt pyinstaller
pc/.venv/Scripts/python.exe -m PyInstaller --noconfirm --clean --onefile --windowed --name ECG-H2 --distpath pc/dist --workpath pc/.build --specpath pc/.build pc/ecg_ble_rx.py
```

生成文件为 `pc/dist/ECG-H2.exe`。运行时同目录会创建 `date/` 保存采集 CSV；构建完成后可直接把 EXE 复制到使用电脑。若 Windows 安全软件拦截首次启动，请按本机策略确认后运行。

### 2.6 预期启动顺序

完整初始化步骤见[第 4.2 节](#42-初始化流程)。上电或复位后，外部可观察到：

1. 先启动 GPIO9 关机监测（内部上拉，低电平消抖 60 ms），创建 BLE TX、BMI270、电池和 ADS 各自的任务，再开始 BLE 广播；传感器故障不会阻止广播和其他传感器运行。
2. ADS 任务独立等待约 2 秒供电稳定，然后配置 ADS1292R。验证配置前后的 ID、寄存器回读，完成校准并注册 GPIO11 下降沿 ISR。
3. ADS 配置完成后等 0.5 秒，启用 DRDY 中断并发送 `SDATAC → START (0x08) → RDATAC`。GPIO23 始终保持低电平；DRDY 没到或数据无效时，每 0.5 秒重发，次数不限。
4. 收到 GPIO11 下降沿并读到有效帧后才进入 RUNNING，GPIO13 按高 2 秒、低 2 秒循环。BLE 客户端每次订阅先收到自检快照，之后收普通数据和后续自检更新。

从 `app_main` 开始到最终成功日志出现数秒延迟属于正常初始化流程。

---

## 3. 硬件接口与引脚

### 3.1 ADS1292R 接线

| ADS1292R 信号 | ESP32-H2 GPIO | 方向 | 固件用途 |
|---|---:|---|---|
| CS | GPIO1 | ESP → ADS | 软件手动片选，低有效；完整 SPI 事务期间保持低 |
| RESET / PWDN | GPIO0 | ESP → ADS | 硬件复位，初始化时拉低约 1 s；正常运行保持高，GPIO9 关机后持续保持低进入掉电模式 |
| DRDY | GPIO11 | ADS → ESP | 数据就绪，低有效，下降沿中断；无下降沿不按正常采样处理 |
| SCLK | GPIO4 | ESP → ADS | SPI 时钟 |
| DOUT / MISO | GPIO3 | ADS → ESP | SPI 数据输入 |
| DIN / MOSI | GPIO5 | ESP → ADS | SPI 数据输出和读数据时的时钟填充值 |
| START | GPIO23 | ESP → ADS | 始终保持低电平，转换由 SPI START（0x08）命令启动 |

固件对上述 ADS/SPI 信号禁用 ESP 内部上拉和下拉。CS、RESET、START 另开启输入感测用于 ESP GPIO 电平诊断，但这不会使它们变成普通输入。板上是否有外部电阻、线路是否接通、ADS 实际管脚电压和 CLK 管脚时钟来源，仍需物理测量确认。

### 3.2 辅助模块

| 模块 | GPIO | 当前状态 |
|---|---|---|
| BMI270 I²C SCL | GPIO14 | 已集成，400 kHz I²C |
| BMI270 I²C SDA | GPIO12 | 已集成，外部上拉，地址 0x68 |
| BMI270 INT1 | GPIO10 | 已集成，active-low 下降沿，60 ms 超时轮询回退 |
| 电池 ADC | GPIO2 | 已集成，13 kΩ/15 kΩ 分压，每 5 s 更新 |
| 锁定关机输入 | GPIO9 | 内部上拉；启动后持续 LOW 至少 60 ms 触发，不与 BMI270 INT1 共用 |

GPIO26/GPIO27 属于 ESP32-H2 USB-Serial/JTAG 功能，不应改作普通 GPIO。

### 3.3 START、DRDY 和运行状态指示

- **START 使用 SPI 命令模式：** GPIO23 在复位、配置和采集期间始终保持低电平。ECG 任务注册并启用 GPIO11 下降沿中断后，先检查 START pad 为低，再发送 `SDATAC (0x11) → START (0x08) → RDATAC (0x10)`。命令沿用 ESP 硬件 SPI，不改为 GPIO bit-bang；事务间保留至少 4 个 ADS 时钟周期的余量。发送成功只说明 SPI 事务完成，仍需用 DRDY 和有效帧确认转换。
- **DRDY 低有效：** ADS 的 GPIO11 下降沿通知 ECG 任务；SPI 不在 ISR 内执行。BMI270 使用 GPIO10，两个传感器共用 GPIO ISR 服务，但有各自的 handler 和计数。
- **GPIO13 运行状态：** 收到 DRDY 并验证有效帧才进入 RUNNING，按高 2 秒、低 2 秒交替驱动；启动中、停止和故障时保持低。GPIO13 不表示 PC 已收到数据。

输出引脚启用了输入回读，START / RESET 实际 ESP pad 电平会打印到日志中。SPI 命令模式下 `START GPIO23=0`、`RESET GPIO0=1` 是正常运行电平；ESP pad 回读不能替代 ADS 实际管脚测量。

### 3.4 GPIO9 锁定关机（无自动唤醒）

GPIO9 为内部上拉输入；程序运行后每 20 ms 检查一次，检测到连续低电平至少 60 ms 后锁定关机请求，不要求额外的外部上拉。

关机任务先等待初始化和已启动的采集 / 发送任务到达安全边界，不会强行中断 SPI / I²C 事务或删除持有总线锁的任务。初始化失败时仍保留 GPIO9 监测；若按键发生在初始化或远程重配置期间，会先完成当前操作再关机，60 ms 不是整个关机过程的固定时长。

| 对象 | 关机动作 / 最终状态 |
|---|---|
| ADS1292R | GPIO0 `PWDN/RESET` 持续 LOW，并保持到深睡期间；不是拉低后释放的复位脉冲；START LOW、CS HIGH |
| BMI270 | 关闭中断映射及输出，`PWR_CTRL=0x00` 关闭加速度、陀螺仪、辅助接口和温度，启用 advanced power save；回读确认后释放 I²C |
| 电池 ADC | 停止测量，释放校准句柄及 ADC 单元 |
| BLE | 拒绝新控制和数据，停止广播、连接、NimBLE host 与 controller；不会因断开再次广播 |
| GPIO13 | 持续 LOW，其他已使用引脚按低泄漏状态保持；SDA/SCL 不拉低，避免消耗外部上拉电流 |
| ESP32-H2 | 禁用所有唤醒源，进入 Deep-sleep；不配置 GPIO、定时器、USB 或无线唤醒 |

关机请求一旦锁定，**松开 GPIO9 或发送 BLE START 都不会恢复**。只有硬件 RST / EN 复位或重新上电才会重新启动；GPIO9 关机与远程 STOP 分离，STOP 仍允许 START 恢复并保留 BLE、BMI270 和电池回传。

**GPIO9 也是 ESP32-H2 的启动绑带引脚。要先松开 GPIO9，再按 RST，否则可能进入下载模式而不是运行应用。** GPIO9 不再用作 BMI270 中断；BMI270 INT1 固定接 GPIO10，ADS DRDY 接 GPIO11。

USB 日志会先输出 `GPIO9 LOW: shutdown latched`，最终输出 `POWER OFF: no wake sources`。传感器关机验证失败会明确打印错误，仍继续让 MCU 深睡，不通过自动重启恢复。实际验证时应确认日志、BLE 停止、GPIO0 持续 LOW，并测量整板电流；本功能尚未完成实板功耗验收。

**功耗边界：** 当前没有已确认的传感器供电开关，软件只能进入传感器低功耗状态，不能物理切断 3.3 V。电池的 13 kΩ + 15 kΩ 分压仍耗电：`I = Vbat / 28 kΩ`，在 4.2 V 时约 **150 µA**；稳压器、板上指示灯等也可能继续耗电，不能把 MCU 的深睡电流当成整板电流。

---

## 4. 固件结构与初始化流程

### 4.1 当前构建内容

`firmware/main/CMakeLists.txt` 编译 ECG / 呼吸、BLE、BMI270、电池 ADC 和关机协调模块。`app_main()` 是唯一固件入口。

### 4.2 初始化流程

```text
app_main
  ├─ 启动 GPIO9 关机监测，初始化队列和封包
  ├─ ble_tx_task：订阅 → 首发 SELFTEST → 同流转发数据、每 1 s 发合并 STATUS
  ├─ bmi270_task：I²C ID/配置校验 → INT1 / 轮询 → 六轴和自检
  ├─ battery_task：校准 ADC → 每 5 秒采样 → 电池自检快照由状态包每秒发送
  ├─ ecg_task：等待 ADS 上电 2 s → GPIO/SPI → 硬件与软件 RESET
  │    → 配置前 ID → 寄存器写入与回读 → OFFSETCAL 150 ms
  │    → WAKEUP / RDATAC → 配置后 ID → 注册 DRDY ISR
  │    → 0.5 s 延时 → 使能 DRDY → SDATAC / SPI START / RDATAC
  │    → 收到下降沿且帧有效则采集，否则每 0.5 s 重试
  └─ 启动 BLE 广播；不等待任一传感器完成
```

远程 START / 寄存器重配置同样等待配置完成后 0.5 秒再发 SPI START，控制应答先报告「启动中」，不等待无限重试。就绪时先报告 RUNNING，再发送新采集周期的数据。远程 STOP 停止重试，对已初始化的 ADS 执行硬件复位，不写寄存器、不发送 SPI 命令。上电时配置失败则由 ADS 任务约 5 秒后重新配置，不妨碍 BLE、IMU 或电池。

### 4.3 初始化成功判定

以下两类错误会使 `ads1292r_init()` 失败：

1. SPI 总线、寄存器读写或 `OFFSETCAL (0x1A)` 事务失败；
2. 读取到的设备 ID 不符合 ADS1292R 定义。

可写配置回读不一致会打印 `MISMATCH` 并拒绝初始化；`LOFF_STAT` 和 `GPIO` 的运行时读回值仅打印，不作固定值比较。GPIO11 中断设置失败时，采集状态为 FAULT；START pad 或发送失败则报告失败并继续按 0.5 秒周期重试。

关键启动日志应包括：

```text
ADS1292R device ID verified
ADS1292R register configuration verified
starting ADS1292R offset calibration: OFFSETCAL (0x1A)
ADS1292R offset calibration complete; waited 150 ms
ADS1292R prepared; RDATAC active, START GPIO23=0 ...
ADS DRDY ISR registered: GPIO11 falling edge ...
ADS configuration verified (ID=0x73); first SPI START in 500 ms
ADS SPI START (0x08) sent; RDATAC (0x10) sent; hardware START GPIO23 drive=LOW pad=0 ...
ADS DRDY + valid frame confirmed (START attempts=..., status=0xCxxxxx)
ADS DRDY: ... irq_hz=... valid_hz=...
```

本工程硬件为 ADS1292R；RESP1/RESP2 按 ADS1292R 数据手册定义使用。

---

## 5. SPI、采样与串口协议

### 5.1 SPI 参数

ADS1292R 使用 SPI Mode 1：

- CPOL = 0；
- CPHA = 1；
- SCLK 空闲低电平；
- 在高电平相位采样；
- 软件手动控制 CS；
- 命令／寄存器通信为 500 kHz，RDATAC 数据读取为 1 MHz；
- SPI 结束后保持 CS 低至少 10 μs，CS 拉高后再保留 10 μs 空闲间隔。

命令／寄存器使用较低速度，为本地数据手册 §8.5.2.10 的多字节命令解码时间保留余量。CS 延时按 §8.5.1.1 的至少 4 tCLK 要求设置；时序表给出的 tCLK 上限为 2.170 μs，10 μs 覆盖这四个周期。数据读取使用一次 `spi_device_transmit()` 发送 9 个 `0x00` 并读取 9 字节，使读取期间 DIN 保持低。以上时序余量修正不能证明 DRDY 问题已解决，仍需实板验证。

### 5.2 命令事务

每个命令事务的基本结构为：

```text
CS = LOW
等待约 5 us
发送命令/寄存器帧
等待约 5 us
CS = HIGH
```

### 5.3 原始数据帧

ADS1292R 每帧为 9 字节，共 72 个 SCLK 脉冲：

```text
STATUS[23:16] STATUS[15:8] STATUS[7:0]
CH1[23:16]    CH1[15:8]    CH1[7:0]
CH2[23:16]    CH2[15:8]    CH2[7:0]
```

### 5.4 采样任务状态机

RDATAC 模式下，DRDY 下降沿表示新数据就绪。GPIO11 ISR 计数、记录 SYSTIMER 微秒时戳并通知 ECG 任务；任务通过 SPI 产生 72 个时钟读取 `STATUS + CH1 + CH2`，数据读取期间 DIN 保持低（9 个 `0x00` dummy 字节）。DRDY 会在读取的第一个 SCLK 下降沿回高；不能把这个高电平当成新数据就绪信号。

```text
GPIO11 下降沿 ISR → ECG task notification
    → 读取 9 字节（ads1292r_read_data）
    → 检查 STATUS 高四位为 1100b、低 13 位为零
    → CH1/CH2 原始点、逐点 DRDY 序号与时戳 → PC 保存 CH1 原始值，默认 FIR 抗混叠后 10:1 抽取
    → BLE DATA v3 → ecg_ble_rx.py 显示、分析和记录
```

ADS 只有最新一帧，累计通知不能用于补读旧帧。漏读记录到合并状态及序号缺口，不补造采样。USB 的 `valid_hz` 统计实际有效 IRQ 读取。

启动后 0.5 秒内缺少有效 IRQ 帧时，自检区分「未收到 DRDY」和「收到 DRDY，但无有效帧」。运行中连续 0.5 秒没有有效帧也会进入同一重试流程，并切换采集周期，避免跨中断进行心电分析。不用 DRDY 电平轮询代替下降沿确认。手动 STOP 不计为故障，也不会自动重启。

### 5.5 BLE 数据和 USB 日志边界

默认整合固件通过 BLE 二进制通知回传 ECG / 呼吸、BMI270、电池、状态和控制应答；包格式详见 [ECG_BLE_RX.md](ECG_BLE_RX.md)。默认 `USB_DEBUG_OUTPUT=0`，USB 仅输出启动和诊断日志，不输出逐帧 `ecg,...` 文本。

各类帧的发送时机、MTU 分片与丢包定位见[数据流、发送时序和丢包](ECG_BLE_RX.md#数据流发送时序和丢包)。

从仓库根目录运行 `python pc/ecg_ble_rx.py` 启动图形界面，或追加 `--cli` 使用命令行。

---
## 6. ADS1292R 寄存器配置

本节只记录 ADS1292R 的**寄存器地址、位定义和全部编码含义**，用于后续查询。这里不保存固件当前写入值、当前回读值或某次测试快照。

> **查询固件当前值：** 查看 `firmware/main/ads1292r_driver.c` 中 `ads1292r_configure_registers()` 的 `regs[11]` 数组；本文不保存固件当前值。

TI 数据手册：`ZHCS146C / SBAS502C Rev. C`，寄存器映射和字段说明位于第 8.6 节（PDF 第 51～61 页）。

> **地址注意：** `RESP2` 寄存器地址是 `0x0A`，不是 `0x10`。`0x10` 是 `RDATAC` 命令；`OFFSETCAL` 校准命令是 `0x1A`。

### 6.1 查询与维护规则

- 固件使用从 `CONFIG1 (0x01)` 开始的连续 `WREG` 事务覆盖 `CONFIG1`～`GPIO`；
- `LOFF_STAT (0x08)` 的低 5 位是运行时只读状态，不能按普通配置值维护；
- 下面的表格只用于查询 TI 定义和复位值，不用于推断某次固件构建的当前值。

#### TI 数据手册复位值（不是固件当前值）

下表只记录芯片上电/复位后的 TI 定义值，不能用来判断当前固件实际写入了什么：

| 地址 | 寄存器 | TI 复位值 | 访问属性 |
|---:|---|---:|---|
| `0x00` | `ID` | `XX` | 工厂编程，只读 |
| `0x01` | `CONFIG1` | `0x02` | R/W |
| `0x02` | `CONFIG2` | `0x80` | R/W |
| `0x03` | `LOFF` | `0x10` | R/W |
| `0x04` | `CH1SET` | `0x00` | R/W |
| `0x05` | `CH2SET` | `0x00` | R/W |
| `0x06` | `RLD_SENS` | `0x00` | R/W |
| `0x07` | `LOFF_SENS` | `0x00` | R/W |
| `0x08` | `LOFF_STAT` | `0x00` | bit6 配置；低 5 位只读状态 |
| `0x09` | `RESP1` | `0x00` | R/W，ADS1292R 专用 |
| `0x0A` | `RESP2` | `0x02` | R/W，ADS1292R 专用 |
| `0x0B` | `GPIO` | `0x0C` | R/W |
### 6.2 启动时 OFFSETCAL 失调校准

每次启动时，固件都会在转换开始前执行一次校准：

```text
1. START(GPIO23) 保持 LOW，转换尚未开始
2. 退出 RDATAC，写入 CONFIG1～GPIO
3. RESP2.CALIB_ON = 1
4. SPI 发送 OFFSETCAL = 0x1A = 0001 1010b
5. 等待 150 ms
6. WAKEUP
7. RDATAC
8. 配置函数返回时 START 仍为 LOW
9. ECG 任务注册 / 启用 DRDY 中断后，START(GPIO23) 拉 HIGH，开始转换
```

`0x1A` 是独立的系统命令，不是寄存器地址。TI 对 `OFFSETCAL` 的定义是通道失调校准；发送后芯片执行通道偏置校准，后续转换使用校准结果。代码中的实现位置是 `ads1292r_init()` 内的 `ads1292r_send_command(dev, ADS1292_CMD_OFFSETCAL)`。

如果 `OFFSETCAL` SPI 事务失败，初始化立即失败；校准期间不会拉高 START，也不会开始采集。
### 6.3 全部寄存器字段编码查询表

以下表格列出每个字段的全部编码，方便以后直接查询。标记为“保留”的编码不要使用。

#### ID（地址 `0x00`）

| 位段 | 编码 | TI 含义 |
|---|---|---|
| `REV_ID[7:5]` | `000` | 保留 |
|  | `001` | 保留 |
|  | `010` | ADS1x9x device |
|  | `011` | ADS1292R device |
|  | `100` | 保留 |
|  | `101` | 保留 |
|  | `110` | 保留 |
|  | `111` | 保留 |
| bit4 | `1` | 固定读高 |
| bits3:2 | `00` | 固定读低 |
| `REV_ID[1:0]` | `00` | ADS1191 |
|  | `01` | ADS1192 |
|  | `10` | ADS1291 |
|  | `11` | ADS1292 / ADS1292R |

#### CONFIG1（地址 `0x01`）

| 字段 | 编码 | 含义 |
|---|---|---|
| `SINGLE_SHOT` | `0` | 连续转换 |
|  | `1` | 单次转换 |
| bits6:3 | `0000` | 固定要求为 0 |
| `DR[2:0]` | `000` | `fMOD/1024`，125 SPS |
|  | `001` | `fMOD/512`，250 SPS |
|  | `010` | `fMOD/256`，500 SPS |
|  | `011` | `fMOD/128`，1 kSPS |
|  | `100` | `fMOD/64`，2 kSPS |
|  | `101` | `fMOD/32`，4 kSPS |
|  | `110` | `fMOD/16`，8 kSPS |
|  | `111` | 不要使用 |

#### CONFIG2（地址 `0x02`）

| 字段 | 编码 | 含义 |
|---|---|---|
| bit7 | `1` | 固定要求为 1 |
| `PDB_LOFF_COMP` | `0` | 导联脱落比较器关闭 |
|  | `1` | 导联脱落比较器开启 |
| `PDB_REFBUF` | `0` | 内部参考缓冲关闭 |
|  | `1` | 内部参考缓冲开启 |
| `VREF_4V` | `0` | 内部 2.42 V 参考 |
|  | `1` | 内部 4.033 V 参考 |
| `CLK_EN` | `0` | 内部振荡器不连接到 CLK 引脚 |
|  | `1` | 内部振荡器连接到 CLK 引脚 |
| bit2 | `0` | 固定要求为 0 |
| `INT_TEST` | `0` | 内部测试信号关闭 |
|  | `1` | 内部测试信号开启，幅度为 `±(VREFP−VREFN)/2400` |
| `TEST_FREQ` | `0` | 测试信号为 DC |
|  | `1` | 测试信号为 1 Hz 方波 |

#### LOFF（地址 `0x03`）

`COMP_TH` 的同一个编码同时定义比较器正侧和负侧阈值：

| `COMP_TH[2:0]` | 正侧阈值 | 负侧阈值 |
|---|---:|---:|
| `000` | 95% | 5% |
| `001` | 92.5% | 7.5% |
| `010` | 90% | 10% |
| `011` | 87.5% | 12.5% |
| `100` | 85% | 15% |
| `101` | 80% | 20% |
| `110` | 75% | 25% |
| `111` | 70% | 30% |

| 字段 | 编码 | 含义 |
|---|---|---|
| bit4 | `1` | 固定要求为 1 |
| `ILEAD_OFF[1:0]` | `00` | 6 nA |
|  | `01` | 22 nA |
|  | `10` | 6 µA |
|  | `11` | 22 µA |
| bit1 | `0` | 固定要求为 0 |
| `FLEAD_OFF` | `0` | DC 导联脱落检测 |
|  | `1` | AC 导联脱落检测，频率为 `fDR/4` |

#### CH1SET / CH2SET（地址 `0x04` / `0x05`）

两个寄存器字段完全相同，仅通道编号不同。

| 字段 | 编码 | 含义 |
|---|---|---|
| `PDx` | `0` | 通道正常工作 |
|  | `1` | 通道掉电；掉电时 MUX 建议设为 `0001` |
| `GAINx[2:0]` | `000` | PGA ×6 |
|  | `001` | PGA ×1 |
|  | `010` | PGA ×2 |
|  | `011` | PGA ×3 |
|  | `100` | PGA ×4 |
|  | `101` | PGA ×8 |
|  | `110` | PGA ×12 |
|  | `111` | 保留，不要使用 |
| `MUXx[3:0]` | `0000` | 正常电极输入 |
|  | `0001` | 输入短接，用于失调测量 |
|  | `0010` | `RLD_MEASURE` |
|  | `0011` | `MVDD` 电源测量 |
|  | `0100` | 温度传感器 |
|  | `0101` | 内部测试信号 |
|  | `0110` | `RLD_DRP`，正输入接 RLDIN |
|  | `0111` | `RLD_DRM`，负输入接 RLDIN |
|  | `1000` | `RLD_DRPM`，正负输入均接 RLDIN |
|  | `1001` | 将 IN3P/IN3N 路由到该通道 |
|  | `1010` | 保留 |
|  | `1011`～`1111` | TI 未定义，按保留值处理，不要使用 |

#### RLD_SENS（地址 `0x06`）

| 字段 | 编码 | 含义 |
|---|---|---|
| `CHOP[1:0]` | `00` | PGA 斩波频率 `fMOD/16` |
|  | `01` | 保留 |
|  | `10` | PGA 斩波频率 `fMOD/2` |
|  | `11` | PGA 斩波频率 `fMOD/4` |
| `PDB_RLD` | `0` | RLD 缓冲掉电 |
|  | `1` | RLD 缓冲开启 |
| `RLD_LOFF_SENSE` | `0` | RLD 导联脱落检测关闭 |
|  | `1` | RLD 导联脱落检测开启 |
| `RLD2N` | `0` | CH2 负输入不接入 RLD |
|  | `1` | CH2 负输入 `IN2N` 接入 RLD |
| `RLD2P` | `0` | CH2 正输入不接入 RLD |
|  | `1` | CH2 正输入 `IN2P` 接入 RLD |
| `RLD1N` | `0` | CH1 负输入不接入 RLD |
|  | `1` | CH1 负输入 `IN1N` 接入 RLD |
| `RLD1P` | `0` | CH1 正输入不接入 RLD |
|  | `1` | CH1 正输入 `IN1P` 接入 RLD |

#### LOFF_SENS（地址 `0x07`）

| 字段 | 编码 | 含义 |
|---|---|---|
| bits7:6 | `00` | 固定要求为 0 |
| `FLIP2` | `0` | CH2 导联电流方向选择关闭 |
|  | `1` | CH2 导联电流方向选择开启 |
| `FLIP1` | `0` | CH1 导联电流方向选择关闭 |
|  | `1` | CH1 导联电流方向选择开启 |
| `LOFF2N` | `0` | CH2 负输入不参与导联检测 |
|  | `1` | CH2 负输入参与导联检测 |
| `LOFF2P` | `0` | CH2 正输入不参与导联检测 |
|  | `1` | CH2 正输入参与导联检测 |
| `LOFF1N` | `0` | CH1 负输入不参与导联检测 |
|  | `1` | CH1 负输入参与导联检测 |
| `LOFF1P` | `0` | CH1 正输入不参与导联检测 |
|  | `1` | CH1 正输入参与导联检测 |

#### LOFF_STAT（地址 `0x08`）

这是状态寄存器，必须特别区分配置位和只读状态位：

| 位 | 字段 | 编码/状态 | 说明 |
|---|---|---|---|
| 7 | 固定位 | 必须为 `0` | 不可作为普通配置使用 |
| 6 | `CLK_DIV` | `0` | `fMOD=fCLK/4`，用于 `fCLK=512 kHz` |
|  |  | `1` | `fMOD=fCLK/16`，用于 `fCLK=2.048 MHz` |
| 5 | 固定位 | 必须为 `0` | 不可作为普通配置使用 |
| 4 | `RLD_STAT` | `0` / `1` | `0=RLD 已连接`；`1=RLD 未连接`，只读 |
| 3 | `IN2N_OFF` | `0` / `1` | `0=CH2 负电极已连接`；`1=未连接`，只读 |
| 2 | `IN2P_OFF` | `0` / `1` | `0=CH2 正电极已连接`；`1=未连接`，只读 |
| 1 | `IN1N_OFF` | `0` / `1` | `0=CH1 负电极已连接`；`1=未连接`，只读 |
| 0 | `IN1P_OFF` | `0` / `1` | `0=CH1 正电极已连接`；`1=未连接`，只读 |

> **明确结论：`LOFF_STAT` 的低 5 位 `bits[4:0]` 全部是只读运行时状态位。** 这 5 位不能作为普通寄存器配置写入，也不能要求回读必须等于写入的 `0x00`。当前固件 burst 中的 `0x00` 仅用于保持 `CONFIG1`～`GPIO` 的连续地址对齐。只有 `bit6=CLK_DIV` 是可配置位；bit7 和 bit5 是固定要求位。
>
> `LOFF_STAT` 中的电极状态位只有在对应的 `LOFF_SENS` 选择位开启时才有意义。当前只选择 CH2N/CH2P，所以 CH1N/CH1P 状态应忽略。

#### RESP1（地址 `0x09`，ADS1292R 专用）

| 字段 | 编码 | 含义 |
|---|---|---|
| `RESP_DEMOD_EN1` | `0` | CH1 呼吸解调关闭 |
|  | `1` | CH1 呼吸解调开启 |
| `RESP_MOD_EN` | `0` | 呼吸调制关闭 |
|  | `1` | 呼吸调制开启 |
| `RESP_PH[3:0]` | 见下表 | 呼吸解调相位 |
| bit1 | `1` | 固定要求为 1 |
| `RESP_CTRL` | `0` | 内部呼吸控制、使用内部时钟 |
|  | `1` | 内部呼吸控制、使用外部时钟 |

| `RESP_PH[3:0]` | 32 kHz | 64 kHz |
|---|---:|---:|
| `0000` | 0° | 0° |
| `0001` | 11.25° | 22.5° |
| `0010` | 22.5° | 45° |
| `0011` | 33.75° | 67.5° |
| `0100` | 45° | 90° |
| `0101` | 56.25° | 112.5° |
| `0110` | 67.5° | 135° |
| `0111` | 78.75° | 157.5° |
| `1000` | 90° | 不可用 |
| `1001` | 101.25° | 不可用 |
| `1010` | 112.5° | 不可用 |
| `1011` | 123.75° | 不可用 |
| `1100` | 135° | 不可用 |
| `1101` | 146.25° | 不可用 |
| `1110` | 157.5° | 不可用 |
| `1111` | 168.75° | 不可用 |

#### RESP2（地址 `0x0A`，ADS1292R 专用）

| 字段 | 编码 | 含义 |
|---|---|---|
| `CALIB_ON` | `0` | 失调校准功能关闭 |
|  | `1` | 失调校准功能开启；发送 `OFFSETCAL=0x1A` 前必须为 1 |
| bits6:3 | `0000` | 固定要求为 0 |
| `RESP_FREQ` | `0` | 32 kHz |
|  | `1` | 64 kHz |
| `RLDREF_INT` | `0` | RLDREF 使用外部输入 |
|  | `1` | RLDREF 使用内部 `(AVDD−AVSS)/2` |
| bit0 | `1` | 固定要求为 1 |

#### GPIO（地址 `0x0B`）

这里的 GPIO 是 ADS1292R 芯片内部 GPIO1/GPIO2，不是 ESP32-H2 GPIO13 或 GPIO23。

| 字段 | 编码 | 含义 |
|---|---|---|
| bits7:4 | `0000` | 固定要求为 0 |
| `GPIOC[2:1]` | `00` | GPIO2、GPIO1 均为输出 |
|  | `01` | GPIO2 输出、GPIO1 输入 |
|  | `10` | GPIO2 输入、GPIO1 输出 |
|  | `11` | GPIO2、GPIO1 均为输入 |
| `GPIOD[2:1]` | `00` | GPIO2、GPIO1 输出数据均为低 |
|  | `01` | GPIO2 输出低、GPIO1 输出高 |
|  | `10` | GPIO2 输出高、GPIO1 输出低 |
|  | `11` | GPIO2、GPIO1 输出数据均为高 |


### 6.4 回读判定规则

启动时的寄存器回读日志用于确认 SPI 通信和写入操作是否生效。`LOFF_STAT` 的低 5 位由芯片根据电极/RLD 实时状态返回，属于只读状态，不能要求与配置数组相等；`GPIO` 回读也可能反映芯片内部 GPIO 的实时状态。

采样率是否达到代码设置的目标值，应通过 DRDY 周期、PC 端 MCU 时间戳间隔或仪器测量确认。

---
## 7. 故障诊断

### 7.1 初始化失败：GPIO bit-bang 诊断

`ads1292r_diag_pins()` 是低级 GPIO bit-bang 工具，不依赖 ESP-IDF SPI 驱动，主要用于区分硬件和驱动问题。只在专用调试流程中、停止采集且释放 SPI 驱动占用后调用；正式固件不会因 ADS 初始化失败而切换管脚。

诊断会输出：

1. MISO 上拉和浮空电平，判断 DOUT 是否悬空；
2. DRDY 初始电平和复位后的电平；
3. CS 高低电平对 MISO 的影响；
4. bit-bang 发送 SDATAC 后 DRDY 是否变化；
5. bit-bang 读取的 ID；
6. MISO 高电平采样次数；
7. CS、SCLK、MOSI、MISO、DRDY 最终电平。

重点判断方式：

| 现象 | 优先判断 |
|---|---|
| bit-bang 能读到正确的 ADS1292R ID | 芯片、供电和基本连线大概率正常；重点检查 ESP-IDF SPI 参数或事务配置 |
| MISO 有跳变但 ID 不正确 | 检查 SPI 相位、SCLK、CS 时序和信号完整性 |
| MISO 始终为低 | 检查 ADS1292R 供电、RESET、CS 和 DOUT 接线 |
| DRDY 完全不变化 | 检查是否退出复位、时钟/供电是否正常，以及 DRDY 到 GPIO11 的接线 |

正式固件初始化失败时上报失败并保持其他任务运行，不自动切换到 bit-bang，以免改变 SPI 管脚复用；需要时使用独立诊断流程。未进入 RUNNING 时 GPIO13 不翻转。

### 7.2 已初始化但没有数据帧

烧录后查看 `ADS DRDY:` 日志（配置成功后周期约 5 秒），而不是在 USB 中等 `ecg,...` 文本。字段含义：

| 字段 | 含义 |
|---|---|
| `state` | 采集状态：0 STOPPED、1 RUNNING、2 FAULT、3 STARTING |
| `GPIO11` / `START GPIO23` / `RESET GPIO0` | ESP 输入 pad 当前电平，不是只打印驱动意图 |
| `irq_total` / `irq_hz` | ADS GPIO11 真实下降沿 ISR 的累计次数 / 本日志窗口频率 |
| `spi_reads_total` | SPI 成功读取次数（由 DRDY 触发） |
| `valid_total` / `valid_hz` | STATUS 合法的 IRQ 数据读取次数 / 频率，不补点 |
| `timeouts_total` / `spi_errors_total` / `invalid_total` | 通知等待超时 / SPI 失败 / STATUS 非法次数 |
| `last_status` | 最近一次读出的 24 位 STATUS；未读过时为 0 |

诊断方向：

**硬件 START 版本实测（2026-10-08，修改前）**：GPIO11 ISR 注册成功，ESP START / RESET pad 均为高，但首次超时及后续统计仍为 `irq_total=0`、`spi_reads_total=0`。首次超时出现在 BMI270 注册 handler 之前，因此不能把这次无数据直接归因于 BMI270 后续注册覆盖 ADS 中断。本次按要求改为 SPI START 命令模式，硬件 START 始终保持低，实板结果尚待烧录验证；引脚和默认寄存器保持不变。若仍无 DRDY，继续确认 ADS 实际 START / RESET 电平及 CLKSEL / CLK 时钟来源。`CONFIG2.CLK_EN` 只控制内部时钟是否输出到 CLK，不负责选择内部／外部时钟；使用内部时钟要求硬件 CLKSEL 为高，未确认连接前不自动修改时钟设置。

- **GPIO11 HIGH、irq_total 不增长、spi_reads_total=0**：ESP 未观察到新数据就绪，尚不能判定是 ADS 未转换还是 DRDY 连接问题；结合 ADS 侧 START / DRDY / 时钟和供电测量继续区分。
- **GPIO11 LOW、irq_total 不增长**：检查 DRDY 是否卡低，以及 GPIO 中断配置与走线，静态低电平不能证明连续采集。
- **irq_total 增长、spi_errors_total 增长**：收到 IRQ，但 SPI 数据事务失败。
- **spi_reads_total 增长、invalid_total 增长**：事务完成但 STATUS 固定位不符，需要核对 SPI / 读帧时序。
- **irq_hz 和 valid_hz 接近 500**：ESP 侧采集基本符合当前数据率目标；仍需验证 BLE 实收率与丢样。

`GPIO isr service already installed` 如果对应返回 `ESP_ERR_INVALID_STATE`，表示共享服务已存在；每个 GPIO 仍需独立注册 handler。当前 ADS 对每一步的真实失败都会单独打印错误，不再静默继续采集。

### 7.3 有数据但需要验证吞吐量

USB 首个有效数据提示为 `ADS DRDY + valid frame confirmed`。一帧有效不代表持续采样率合格，还要检查后续数据。

进一步检查 `pc/ecg_ble_rx.py` 的 ECG / 呼吸 / IMU 接收率、状态包 `dropped_total` / `bad_frames`、序号与时间连续性，并结合示波器或逻辑分析仪核对 GPIO11 DRDY 周期。目标采样率和寄存器回读不能替代实测，USB IRQ 正常也不等于 BLE 无丢包。

---

## 8. 工程文件

| 文件/目录 | 作用 |
| --- | --- |
| `firmware/main/main.c` | 集成固件入口、采样任务与 BLE 数据包 |
| `firmware/main/ads1292r_driver.c` / `.h` | ADS1292R SPI、复位、寄存器、启动与原始读帧 |
| `firmware/main/ads_control.c` / `.h` | ADS 寄存器白名单和控制协议 |
| `firmware/main/ble_link.c` / `.h` | BLE 广播、通知、分包与命令接收 |
| `firmware/main/bmi270_driver.c` / `.h` | BMI270 I²C、INT1、六轴数据与温度 |
| `firmware/main/bmi270_sensorapi/` | 实际参与编译的 Bosch BMI270 SensorAPI，[许可](reference/BMI270-LICENSE.txt) |
| `firmware/main/battery_adc.c` / `.h` | GPIO2 电池分压 ADC 驱动 |
| `firmware/main/board_selftest.c` / `.h` | 各任务独立发布自检结果，BLE TX 汇总快照 |
| `firmware/main/power_shutdown.c` / `.h` | GPIO9 锁定关机和无唤醒源深度睡眠 |
| `firmware/sdkconfig.defaults` | ESP32-H2、Flash、BLE 和 USB Serial/JTAG 默认配置 |
| `pc/ecg_ble_rx.py` | 电脑端 BLE 接收器 |

---

## 9. 当前集成验收与后续计划

### 9.1 当前阶段的验收重点

1. 确认实际硬件下 DRDY 持续翻转；
2. 统计 PC 端实际接收帧数和 `timestamp_us` 间隔；
3. 确认代码设置的目标采样率与实际帧率一致；
4. 确认长时间运行时没有 USB 阻塞、丢帧或辅助日志插入数据流；
5. 必要时使用示波器/逻辑分析仪确认 START、DRDY、SCLK 和供电。

### 9.2 实板验收顺序

集成镜像完成后，按以下项目进行实板验收：

1. 使用 `idf.py -C firmware build` 编译集成镜像，需要实板验证时再烧录；
2. BMI270 INT1 应稳定约 25 Hz；若超时，PC 端标记为 POLL。
3. 用万用表对照 GPIO2 电池电压读数，并确认 5 s 状态更新。
4. 必要时再考虑 WS2812/LED 状态指示及其他辅助数据。

这样可以把芯片通信、数据吞吐和信号处理分层验收，避免多个变量同时变化。

### 9.3 文档维护规则

- 本指南只维护稳定的硬件接口、初始化流程、协议和 TI 参数查询表；
- 接线、启动方式或验证结论变化时，更新本指南对应章节；
- 如需保留测试事实，补充带日期的测试记录，不要用测试日志替代参数说明；寄存器当前值始终以代码为准。

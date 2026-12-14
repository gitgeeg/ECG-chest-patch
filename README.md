# ECG-H2

基于 ESP32-H2、ADS1292R 和 BMI270 的心电、呼吸与体动采集工程。固件通过 BLE 广播 `ECG-H2`；电脑端负责实时显示、信号分析、设备控制及 CSV 保存。USB Serial/JTAG 用于烧录和诊断日志。

[演示视频](https://www.bilibili.com/video/BV1TTH969EQR/) · [立创开源硬件](https://oshwhub.com/git-key/project_arvzjdvd) · [中英文项目介绍](docs/project-overview.md)

![ECG-H2 胸贴实物](docs/images/chest-patch.webp)

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| [`firmware/`](firmware/) | ESP-IDF 固件，包含板级驱动、采集任务和 BLE 服务 |
| [`pc/`](pc/) | Python BLE 接收器、滤波与分析模块及依赖清单 |
| [`docs/`](docs/) | 固件指南、接收器说明、项目介绍和硬件参考资料 |
| [`hardware/`](hardware/) | Hardware PCB project source |

## 编译和烧录固件

在已加载 **ESP-IDF v6.0.1** 的终端中，从仓库根目录执行：

```powershell
idf.py -C firmware build
# 需要烧录时另行执行，COMx 替换为实际串口
idf.py -C firmware -p COMx flash monitor
```

目标芯片和板级默认配置在 [`firmware/sdkconfig.defaults`](firmware/sdkconfig.defaults)；本地生成的 `firmware/sdkconfig` 与 `firmware/build/` 不纳入 Git。

## 运行电脑端

在启用蓝牙的电脑上，从仓库根目录执行：

```powershell
python -m pip install -r pc/requirements-ecg.txt
python pc/ecg_ble_rx.py
# 仅命令行
python pc/ecg_ble_rx.py --cli
```

采集会话保存在 `pc/date/`，不纳入 Git。

## 文档

- [固件构建、接线与排障](docs/firmware.md)
- [BLE 接收器、控制协议与 CSV 格式](docs/ECG_BLE_RX.md)
- [项目介绍](docs/描述.md)
- [引脚图、芯片手册与第三方许可](docs/reference/)
- [PCB hardware project](hardware/pcb/ECG-H2-PCB.epro2) (LCSC EDA)

本工程用于开发和验证，不用于临床诊断。

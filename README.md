# ECG-H2

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25188781.svg)](https://doi.org/10.5281/zenodo.25188781) [![License: CC BY-NC-SA 4.0](https://img.shields.io/badge/License-CC%20BY--NC--SA%204.0-lightgrey.svg)](LICENSE)

基于 ESP32-H2、ADS1292R 和 BMI270 的心电、呼吸与体动采集工程。固件通过 BLE 广播 `ECG-H2`；电脑端逐点保存原始 ADC，默认对呼吸通道执行 FIR 抗混叠后 10 倍抽取，并支持全速调试、实时分析、设备控制及 CSV 保存。USB Serial/JTAG 用于烧录和诊断日志。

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

合并烧录镜像位于 [`firmware/ECG-H2_firmware_merged.bin`](firmware/ECG-H2_firmware_merged.bin)，可用 [WelinkLab Flasher](https://flasher.welinklab.com/) 选择 ESP32-H2、添加该镜像并从 `0x0` 开始烧录。PC 端已打包程序见 `pc/dist/ECG-H2.exe`；源码构建和网页烧录步骤见[固件指南](docs/firmware.md)。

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
- [V1.1 更新说明](docs/releases/V1.1.md)
- [项目介绍](docs/描述.md)
- [引脚图、芯片手册与第三方许可](docs/reference/)
- [PCB hardware project](hardware/pcb/ECG-H2-PCB.epro2) (LCSC EDA)

本工程用于开发和验证，不用于临床诊断。

## 许可证、引用与版本归档

- 本项目原创的固件、PC 端代码、PCB 工程和文档按 [CC BY-NC-SA 4.0](LICENSE) 发布：允许署名和以相同方式共享，但不得用于商业用途。
- `firmware/main/bmi270_sensorapi/` 中的 Bosch Sensortec BMI270 API 受其 BSD-3-Clause 许可证约束，见 [`THIRD-PARTY-NOTICES.md`](THIRD-PARTY-NOTICES.md) 和 [`docs/reference/BMI270-LICENSE.txt`](docs/reference/BMI270-LICENSE.txt)。
- V1.0 固定版本归档 DOI：[`10.5281/zenodo.25188782`](https://doi.org/10.5281/zenodo.25188782)。项目的最新版本 DOI：[`10.5281/zenodo.25188781`](https://doi.org/10.5281/zenodo.25188781)，引用信息见 [`CITATION.cff`](CITATION.cff)。
- 本项目为第一版科研与实验验证用途，不是医疗器械，不用于临床诊断或治疗。遇到问题请[提交 Issue](https://github.com/gitgeeg/ECG-chest-patch/issues)，或加入 QQ 群 **546926675**。

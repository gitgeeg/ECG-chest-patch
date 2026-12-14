# 贡献指南

感谢你关注 ECG-H2。这个仓库面向科研和实验验证，欢迎通过 Issue、文档改进和 Pull Request 提交贡献。

## 提交 Issue

- 使用 GitHub Issue 模板，并提供硬件版本、固件版本、PC 系统、复现步骤和相关日志。
- 不要在 Issue 中公开个人信息、患者数据、密钥或完整的蓝牙抓包。
- 安全问题请先阅读 [`SECURITY.md`](SECURITY.md)，不要直接公开漏洞细节。

## Pull Request

1. 从 `main` 创建分支，并保持改动范围清晰。
2. 固件改动请说明 ESP-IDF 版本、目标芯片和烧录验证结果。
3. PC 端改动请更新依赖清单，并尽量提供最小复现步骤。
4. 不要提交 `firmware/build/`、`firmware/sdkconfig`、虚拟环境、采集数据或本地工具配置。
5. 提交前检查文档、许可证和第三方声明是否仍然准确。

## 许可

本项目原创内容按 [CC BY-NC-SA 4.0](LICENSE) 发布。提交 Pull Request 即表示你有权按该许可证授权所提交的内容；第三方组件仍受其各自许可证约束，详见 [`THIRD-PARTY-NOTICES.md`](THIRD-PARTY-NOTICES.md)。

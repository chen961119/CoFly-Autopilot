# CoFly Autopilot 文档

CoFly Autopilot（Collaborative Distributed Autopilot，分布式协同飞控系统）的项目介绍和快速开始见 [仓库首页](../README.md)。

## 现行文档

| 文档 | 阅读目的与维护范围 |
| --- | --- |
| [三机实板测试大纲](three-board-bench.md) | 手头设备的接线、分阶段操作、判据与[现场记录表](three-board-bench-record.csv) |
| [测试脚本提示词](three-board-bench-prompts.md) | 分阶段开发多端口采集、控制与链路分析、日志核对和报告 |
| [Teensy 4.1 真板测试单](teensy41-rtos-bench-test.md) | 仪器、信号注入、追踪及电脑端回放扩展项目 |
| [系统架构](architecture.md) | 实现边界、模块职责、主循环及修改入口 |
| [线程、全局变量与日志](thread-dataflow.md) · [交互索引](thread-dataflow.html) | 按线程和变量查读写关系、整包与分散更新、外部来源、参数持久化和实飞 CSV 列 |
| [控制架构](control-architecture.md) | 主从流程、目标与输出接口、模式、混控和融合 |
| [分段滚转内环](segmented-roll.md) | 原机 PID 参数复用、两段到六片副翼的映射及无中心迎角闭环对照 |
| [三机增量式反步滚转](roll-ibs.md) | 两级指令模型、角加速度反馈、舵效分配与柔性 SIL 对照 |
| [简单空速控制](airspeed-control.md) | 增稳空速 PI、反馈低通、目标映射、回退与调参 |
| [俯仰 INDI](indi-variable-naming.md) | 控制公式、PWM 与逻辑输出换算、变量单位和模型限制 |
| [固件指南](firmware-guide.md) | 编译、配置、接线、锁定、方向迁移及日志 |
| [X6 数传接入](x6-radio.md) | 数传接线、供电、配置及 USB/X6 自动选择 |
| [参数与持久存储](parameter-storage.md) | 首次配置、参数注册、SD/EEPROM、V8 格式及迁移 |
| [软件需求](requirements.md) | 唯一需求编号、目标行为及验收矩阵；不代表全部已实现 |

每个主题只在对应文档维护详细说明，其他文档通过链接引用。现行约定以这些文档及实际源码为准；历史方案不作为配置步骤。

## 配套工具

| 入口 | 内容 |
| --- | --- |
| [USB / X6 地面站](../tools/ground_station/README.md) | 参数配置、协议、SD 恢复与电脑端使用 |
| [飞行数据浏览器](../tools/flight_data_browser/README.md) | SD 日志、多机曲线、FFT 和数据导出 |
| [板上调试](../tools/teensy_debug/README.md) | TeensyDebug 环境与 VS Code 调试 |
| [参数板上测试记录](../tools/ground_station/BOARD_TEST_REPORT.md) | 2026-10-07 的测试范围与结果 |

源码维护入口见 [源码目录](../src/README.md)、[参数模块](../src/parameters/README.md) 和 [机间通讯模块](../src/links/README.md)。

## 研究与历史

- [Zhu 等（2025）参考论文](references/zhu-2025-morphing-control.pdf)：Aerodynamics-Driven Morphing Control and Flight Test for Compound Flexible Multibody Aircraft。
- [研究方法与控制演进](archive/CONTROL_ARCHITECTURE_ANALYSIS.md) 记录论文与实现的区别、历史五体分配模型及旧版对照结论。

2026-10-18 整理时，重复专项报告已并入上述主题，过期仓库快照与未实施方案已移除，`validation` 目录中的数值结果、补丁和方法文件已删除。历史软件检查不作为当前工作区或实机验证通过的证明。

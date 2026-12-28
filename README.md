# CoFly Autopilot

**面向多体飞行器、大展弦比柔性飞行器及编队的分布式协同飞控系统。**

| 名称 | 统一写法 |
| --- | --- |
| 仓库名 | `CoFly-Autopilot` |
| 项目名 | CoFly Autopilot |
| 英文全称 | Collaborative Distributed Autopilot |
| 中文名称 | 分布式协同飞控系统 |

CoFly 表达协同飞行，Autopilot 明确飞控定位；项目名称不限定机体构型，分布式架构由正式全称补充。

## 项目概况

当前实现是基于 Teensy 4.1、FreeRTOS、Arduino 驱动和 PlatformIO 的飞控固件，由 dRehmFlight 演化而来。它支持 A–G 节点的主从级联通信、姿态与构型控制、本机俯仰 INDI、执行器输出、SD 日志及 USB 参数配置。

串联构型可扩展至 `F-D-B-A-C-E-G`，飞机身份通过参数配置，机数使用编译宏 `COFLY_AIRCRAFT_COUNT`，也支持单机运行。现有多机混控按构型使用固定系数。通用编队控制属于扩展方向。实现边界见 [架构说明](docs/architecture.md)。

阅读固件可从[线程索引与单轮控制流程](src/README.md)开始。[src/tasks](src/tasks/) 集中存放线程入口与调度代码。控制算法、混控和传感器处理分别位于 [control](src/control/)、[mixer](src/mixer/) 和 [imu](src/imu/) 等功能目录。

## 快速开始

1. 安装 PlatformIO Core，或在 VS Code 中安装 PlatformIO IDE，并确保终端可以运行 `pio`。
2. 在 [flight_config.h](src/config/flight_config.h) 中确认 IMU 和控制模式。飞机身份通过地面站参数页设置，修改后重启生效；组合数量在 [aircraft_config.h](src/config/aircraft_config.h) 通过 `COFLY_AIRCRAFT_COUNT` 设置，同一数量和硬件配置的 A～G 节点共用固件。参数维护入口见[参数模块](src/parameters/README.md)。
3. 在仓库根目录构建：

```sh
pio run -e teensy41
```

连接 Teensy 后上传，或打开串口监视器：

```sh
pio run -e teensy41 -t upload
pio device monitor -e teensy41
```

固件产物位于 `.pio/build/teensy41/firmware.hex`。FreeRTOS 内核与 Teensy 4.1 板级移植随仓库保存在 [lib/freertos-teensy](lib/freertos-teensy)，清理 `.pio/` 后仍可直接编译这份源码。其余外部依赖由 PlatformIO 按 [platformio.ini](platformio.ini) 获取。完整配置、接线与构建说明见 [固件指南](docs/firmware-guide.md)。

实机 CH1～CH5（引脚 2～6）均使用 FlexPWM，刷新率为 **200 Hz**（每帧 5 ms），包括 CH4 油门。控制循环仍为 500 Hz。连接前请逐路确认舵机和电调支持 200 Hz PWM。

> 首次上电、固件变更或节点身份切换后应拆桨测试。锁定输出为本机通道的绝对 trim；默认油门 trim 为 1500 μs、映射 mode 为 0。普通单向 1000～2000 μs 电调可将油门 mode 设为 1、trim 设为 1000、min/max 设为 1000/2000、rev 设为 1，最终油门命令 0/0.5/1 对应 1000/1500/2000 μs。连接电调前必须核对其安全输入及实际 PWM，详见 [执行器锁定说明](docs/firmware-guide.md#执行器锁定与限幅)。

## 配套工具

- [飞行数据浏览器](tools/flight_data_browser/README.md)：读取 SD 日志，多文件对比、子图、飞行区段、FFT 和 CSV 导出。
- [USB / X6 地面站](tools/ground_station/README.md)：通过 USB 或 3DR X6 读取、修改与保存本机参数，查看姿态和构型，支持 SD 恢复和串口日志。
- [Teensy 板上断点调试](tools/teensy_debug/README.md)：通过 `teensy41_debug` 环境与 VS Code 调试板上固件。
- [多机 HITL](tools/teensy_hitl/README.md) 的主机入口是 [buildHIL.m](tools/teensy_hitl/buildHIL.m)，再运行 [initHIL.m](tools/teensy_hitl/initHIL.m)。固件单独使用 `teensy41_hil`，固件、Simulink 对象和 Python 模拟器跟随 `COFLY_AIRCRAFT_COUNT`。

## 仓库结构

```text
CoFly-Autopilot/
├── src/                      # 主循环及各模块的头文件与实现
│   ├── config/               # 固件配置与飞机身份
│   ├── control/              # 控制模式、分配与运行状态
│   ├── sensors/              # 传感器、滤波与姿态估计
│   ├── actuators/            # 执行器输出与 PWM 限制
│   ├── links/                # CAN FD 机间通信与日志对时
│   ├── ground_station_service/ # USB / X6 地面站服务
│   ├── radio_comm/           # 遥控接收
│   ├── telemetry/            # X6 双向数传
│   ├── system/               # 时钟、锁定与重启
│   ├── diagnostics/          # 诊断输出与固件调试
│   ├── hil/                  # 仅 HITL 固件编译的板端模块
│   ├── interface/            # 按键与 OLED
│   ├── logging/              # SD 日志
│   ├── math/                 # 数学工具
│   └── parameters/           # 参数声明、注册、编解码、存储与 USB 服务
├── lib/                      # 随仓库保存的驱动和依赖库
├── tools/
│   ├── flight_data_browser/  # Python 飞行日志读取与分析
│   ├── ground_station/       # USB / X6 地面站与测试
│   ├── teensy_debug/         # 板上调试脚本、配置模板与调试库
│   └── teensy_hitl/          # HITL 上位机、动力学模型、验证与专用依赖
├── docs/
│   ├── README.md             # 文档导航
│   ├── architecture.md       # 当前架构与模块职责
│   ├── firmware-guide.md     # 固件配置、硬件和运行说明
│   ├── requirements.md       # 编号需求与验收矩阵
│   ├── references/           # 参考论文
│   └── archive/              # 历史源码分析
├── platformio.ini            # 构建、上传、调试与依赖配置
├── README.md                 # 项目入口
└── .gitignore                # 构建产物和本机文件忽略规则
```

## 文档与开发

详细资料见 [文档导航](docs/README.md)，目标需求和验收准则见 [软件需求说明](docs/requirements.md)。修改控制逻辑后应执行完整构建，涉及硬件行为的改动应记录地面验证及对应飞行试验结果。历史分析保留原版本的结论和行号，查找现行代码请使用架构文档中的模块入口。

项目源码与文档统一使用 UTF-8；`.pio/`、`.vscode/`、Python 环境和打包产物属于本机生成文件，不提交到仓库。

飞机身份可通过 USB 参数页设置，组合数量由 `COFLY_AIRCRAFT_COUNT` 编译宏决定；A～G 共用同一数量及硬件配置的固件；首次使用需配置身份并重启。[参数存储和迁移说明](docs/parameter-storage.md)。

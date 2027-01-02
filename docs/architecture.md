# CoFly Autopilot 系统架构

## 定位与实现边界

CoFly Autopilot（Collaborative Distributed Autopilot，分布式协同飞控系统）面向多体飞行器、大展弦比柔性飞行器及编队。当前实现基于 Teensy 4.1 的 A～G 多体级联控制；通用编队控制属于扩展方向。

七机物理顺序为 `F-D-B-A-C-E-G`。A 接收遥控输入，计算组合控制并向左右链路分发；从节点执行本机控制、安装映射和状态回传。`aircraft_id` 是重启生效的身份参数，数量由 `COFLY_AIRCRAFT_COUNT` 编译宏决定，支持 1/3/5/7；同一数量及硬件配置的各节点共用固件。首次设置见 [参数与持久存储](parameter-storage.md#第一次使用)。

当前多机混控采用构型相关的固定系数。旧五体动态分配模型的数学结构和论文方法见 [研究方法与控制演进](archive/CONTROL_ARCHITECTURE_ANALYSIS.md)。

## 模块与修改入口

从[按线程读源码](../src/README.md)可以直接进入每个任务的单轮处理函数。下面列出几个跨线程的入口。

| 要查看的内容 | 入口 |
| --- | --- |
| 上电初始化与线程创建顺序 | [startup.cpp](../src/tasks/startup.cpp) 与 [startupTask](../src/tasks/freertos.cpp) |
| 线程栈、优先级、周期、通知、队列和互斥 | [tasks/freertos.cpp](../src/tasks/freertos.cpp) |
| 传感器配置、飞机身份和串口映射 | [config](../src/config/) |
| 控制计算、输入和输出快照 | [控制入口](../src/tasks/control_task.cpp)、[控制计算](../src/control/control_pipeline.cpp) 与 [控制快照](../src/control/control_snapshots.cpp) |
| 执行器、PWM 和锁定 | [Mixer](../src/mixer/) 与 [flight_lock.cpp](../src/system/flight_lock.cpp) |
| 内存参数与持久化 | [Parameters](../src/parameters/) 与 [Storage](../src/storage/) |
| 串口收包、按帧分发 | [UART 驱动](../src/system/uart_rx.cpp) 与 [收包缓冲](../src/system/frame_rx.cpp) |

所有线程入口直接放在 `src/tasks/`。各功能独立成目录，跨模块引用相对 `src` 根目录。控制接口见 [控制架构](control-architecture.md)，参数注册与格式见 [参数与持久存储](parameter-storage.md)。

## FreeRTOS 任务与数据流

Teensy 4.1 的 i.MX RT1062 使用单核 Cortex-M7。工程采用 FreeRTOS 11.2.0 的 Teensy 板级移植 v4，并锁定配套 Arduino core。NXP SDK 提供同芯片评估板的官方 FreeRTOS 支持。Teensy 移植由社区维护，上游将它标为实验性。[PJRC 板卡规格](https://www.pjrc.com/store/teensy41.html) · [NXP SDK](https://mcuxpresso.nxp.com/mcuxsdk/latest/boards/RT/evkbmimxrt1060/index.html) · [板级移植及限制](https://github.com/tsandmann/freertos-teensy)

`setup()` 创建一次性任务 `Startup` 并启动调度器。`Startup` 先创建 `Storage`，由它初始化日志、恢复参数并完成必要的存储迁移。挂接舵机、写入本机锁定 trim 和初始化设备后，`Startup` 分别检测 MS4525 和 MT6701，各最多尝试三次。只给返回完整数据的设备创建采集任务。检测到 MS4525 时等待 `AirspeedSensor` 完成开机校零，再初始化姿态、控制、队列和其余任务。所有必需句柄就绪后，`Startup` 放行已创建的空速采集任务并删除自身。

辅助传感器齐全并启用 GPS 时，实飞主机有 15 个常驻应用任务。从机不创建 `Radio` 和 `Flight Mode Manager`，最多 13 个。应用任务使用静态分配于片上 OCRAM 的栈。另有内核和板级后台任务。

| 应用任务 | 优先级 | 节拍及外设所有权 |
| --- | ---: | --- |
| IMUSensor | 8 | 每 2 ms 读取所选 IMU，逐样本滤波、解算姿态和角加速度。独占 IMU 采样与标定 |
| Links | 8 | CAN FD 邮箱中断、IMUSensor 发布状态或 Mixer 发布指令后唤醒。状态按机号更新，指令逐机发送，发送受阻时重试最新版本 |
| ImuBasedControl | 8 | 每次有效 IMUSensor 发布后按锁存模式执行手动或增稳分支。增稳先算角度外环，再算角速度内环。完成后通知 Mixer |
| Mixer | 8 | 按版本取最新完整控制结果，混控、写 PWM 并保留该拍的输入。编队主机据此通知 Links 下发指令。锁定请求可独立唤醒，与混控通知合并时只写一次配平 |
| AirspeedBasedControl | 7 | 主机由每份滤波结果触发。计算完整空速 PI，失效时切回遥控油门，发布基础油门快照 |
| Radio | 4 | 主机接收并检查 SBUS 帧，滤波、归一化并锁存八通道，通知 Flight Mode Manager |
| Flight Mode Manager | 4 | 接收通道快照或相关参数变更通知，发布模式、刹车、控制器选择、手动杆量、增稳目标与空速控制开关。内核名称为 `FlightMgr` |
| AirspeedSensor | 3 | 200 Hz 采集 MS4525。主机同线程判定有效性并低通，50 Hz 唤醒 AirspeedBasedControl。运行中校零维持 50 Hz，发布无效状态 |
| [GPS](../src/gps/README.md) | 3 | 独占 Serial7，DMA 接收事件或超时唤醒，按 NAV-PVT 历元发布定位。开机不等待搜星，未接线时后台探测 |
| Rotate | 3 | 每 2 ms 读取 MT6701，读失败后间隔至少 20 ms 重试。归零使用本次有效绝对角 |
| Logger | 3 | 每 20 ms 采集一次控制、测量与状态快照，供数传和诊断读取。允许写日志时无等待入队，通知 Storage |
| HMI（人机交互） | 2 | 每 2 ms 处理按键、模式灯和待发 OLED 数据。首页及 IMU 每 100 ms 检查显示值，GPS 等详情每 200 ms 检查。可见字段未变时不绘制、不申请 Wire1。字段变化时按各显存页的变化列范围分段发送，每次最多 16 字节图像 |
| Telemetry | 2 | USB 收包或 X6 接收事件唤醒，收齐一行后分发。回复就绪、USB 会话变化和发送期限也可唤醒任务 |
| Parameters | 2 | 按通知运行，处理内存参数的校验、提交、查询、标定和调参映射。无事件时阻塞等待 |
| Storage | 1 | 独占 SD 和 EEPROM 读写，处理参数合并保存及重试、USB 文件传输和 50 Hz CSV 日志。按请求或最近的保存、文件超时期限唤醒 |

启动时未识别的设备不再轮询，校准请求立即返回 `SENSOR_NOT_CONNECTED`，接好后需重启。已识别设备运行中短时通信失败时保留原有恢复逻辑。`Rotate` 和 `HMI` 通过互斥锁共用 Wire1。`AirspeedSensor` 独占 Wire2。驱动读写期间允许高优先级任务抢占。各采集任务只在短临界区内发布自己的字段。Logger 一次复制各传感器的最近结果，各字段的最后有效时间相互独立。

按键和地面站共用[标定请求接口](../src/sensors/sensor_calibration.cpp)。一次只接受一个请求。Mixer 确认锁定输出后，IMUSensor、Rotate 或 AirspeedSensor 在自己的采集周期处理标定。等待锁定确认与采样共用 15 秒超时。IMU 和转角将结果交给 Parameters 更新内存，再由 Storage 延迟写 EEPROM。运行中空速校零仅更新内存，采满 100 个新鲜压力样本才计算零点，期间暂停普通空速采集。

当前内核关闭同优先级时间片轮转。Mixer 与姿态控制任务同级，控制任务就绪时不会直接抢占正在运行的 Mixer。Mixer 在读取结果的临界区内检查版本，重复通知不会再次混控。锁定请求独立于控制版本，即使没有新结果也能写入配平并确认锁定。

在 [flight_config.h](../src/config/flight_config.h) 中将 `COFLY_RTOS_TRACE` 从 0 改为 1 即可开启[实板调度追踪](../tools/testing/rtos_trace/README.md)。内核事件写入内存，Storage 在追踪期间最多等待 20 ms 便检查一次缓冲，分批写入独立的 SD 文件。

### IMU 数据如何触发控制

主程序统一调用 `Imu::initialize()`、`Imu::startSampling()`、`Imu::readBatch()` 和 `Imu::filterBatch()`。硬件选择只在传感器层生效。默认启用 BMI088，另外两种 I²C 驱动每次提供一组样本。[驱动配置和采样率](firmware-guide.md#传感器与统一测量接口)

启动时，BMI088 驱动检查加速度计和陀螺仪的芯片 ID，读回加速度计电源状态及两路的采样配置和量程。任一检查失败时 `Imu::initialize()` 返回 `false`，主程序等待 1 秒后重新初始化。

HAPS50 CAN 底板的 U15 引脚 16、1、12、13（INT1 至 INT4）均未接出。芯片独立采样，陀螺仪 2000 Hz、加速度计 1600 Hz。按 [BMI088 数据手册第 4.9 节](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=19) 启用两路硬件 FIFO。`IMUSensor` 每 2 ms 先后读取陀螺仪帧数和加速度计字节数，再按各自的长度读完已有数据。读取期间新到的样本留到下一轮。两路时钟独立，每次实际样本数可以不同，例如连续两轮分别得到 3 和 5 个陀螺仪样本，两轮各发布一次。滤波按各自采样间隔并近似对齐批尾。

`IMUSensor` 在任务内直接处理本批数据，下一批数据由芯片 FIFO 暂存。单批缓冲覆盖芯片的完整容量，陀螺仪可存放 100 组三轴值，加速度计的 1024 字节可容纳 146 组完整的 7 字节数据帧。硬件溢出、异常长度或格式错误时清空两路 FIFO，累计 `fifo_reset`，下一批重建低通及差分历史。原始样本仅在内存中暂存，原 CSV 仍按 50 Hz 记录。

`IMUSensor` 在每个陀螺仪样本上以 0.5 ms 推进 Madgwick、角速度滤波和角加速度差分，校正使用最近的滤波加速度。加速度低通为 100 Hz。所有控制器与机间状态发送共用 40 Hz 二阶低通后的角速度。加速度和陀螺仪的滤波历史跨批保留。上电或 FIFO 复位后，二阶低通以各自的首个有效输入为基准。首个角速度样本没有对应差分，角加速度输出零。第一对连续角速度样本的差分用于初始化角加速度低通。同一增稳批次的角度和角速度环使用相同的实测 IMU 时间间隔。首批默认 2 ms。通知积压时处理最新快照，按上次执行至本次的时间推进，积分步长不截断。

主机 `Radio` 只处理接收机输入。`Flight Mode Manager` 使用最近的有效通道和参数生成控制快照。映射的 CH5～8 发生变化时，它先通知 `Parameters`，本次暂缓发布。`Parameters` 一次提交该批映射值并回告，管理线程重新检查最新通道。没有映射变化的帧直接更新输入快照，等待下一次 IMUSensor 发布，普通 PID 增益修改无需唤醒这两个线程。等待期间如有新帧，保留最新有效杆量。两种模式都继续使用上一份已发布的控制目标。

手动和增稳时，`IMUSensor` 在发布测量的同时锁存目标及两侧最近的有效快照。从机在本机 IMUSensor 发布时锁存上级模式、俯仰目标和上级分配量。`Links` 收到新帧只更新对应一侧的缓存，转发和本机控制互相独立。

[ImuBasedControl 的增稳分支](../src/control/control_pipeline.cpp) 在同一线程内分两步计算，两个阶段间不会重读机间状态、杆量或 IMU。

1. `runOuterLoops()` 先算本机俯仰 PID 或 INDI 的角速度目标。主机同时完成等效或分段滚转、构型角度外环。
2. `runRateLoops()` 使用本批目标与反馈完成角速度控制。偏航只有角速度环，由主机执行。各机还计算本机滚转阻尼。所有结果一起提交。

编队主机首次要等左右侧各收到过一份有效状态，之后每批本机 IMU 都重算滚转与构型。首组未齐时，俯仰、偏航和本机阻尼仍执行。单侧或双侧停发时继续使用对应侧的最后测量。同一批 IMU 之后才收到的机间帧在下一批使用。单机无需等待邻机。上行状态仍按各机有效 IMU 批次发送，目标每架从机 500 Hz。

手动模式下，`ImuBasedControl` 使用该批 IMU 数据计算本机滚转阻尼，主机读取已锁存的手动杆量，从机使用最近的上级指令。遥控或参数更新只改变下一批的输入。切换模式后未执行的旧模式结果失效。俯仰 PID 和 INDI 切换只重建俯仰历史，PID 首个角速度误差只用于建立微分起点。

### Mixer 何时运行

[Mixer](../src/tasks/mixer_task.cpp) 等待 `ImuBasedControl` 发布一整份结果。上级指令和空速更新均不触发混控。主机直接读取已发布的基础油门，叠加差动，不检查空速或重算 PI。两种模式下没有新陀螺仪样本就不产生新控制结果。锁定和标定可独立唤醒 Mixer 写入锁定位置。FlexPWM 按 200 Hz 重复输出最近写入的脉宽。

`imu_missed` 统计跳过的 2 ms IMU 周期。`missed` 统计 Mixer 略过的已发布控制版本。`imu_pwm_us` 在增稳模式表示从本批 IMU 开始读取到写入驱动的时间，手动模式记 0。日志 `dt` 是相邻混控输出间隔。

### Logger 如何配对测量和控制结果

实飞 `Logger` 每 20 ms 取最新一份已混控结果。若错过周期，跳过已过期的采样点。单核上 Mixer 优先级高于 Logger，取到控制结果后直到输出完成都不阻塞。Logger 在临界区内读取本次混控保留的输入和输出，尚未被 Mixer 采用的结果不参与采样。每条新控制记录的本机 IMU、邻机姿态和滚转角速度与控制器使用的数值一致。链路新鲜度、辅助传感器和接收机状态取采样时的值。

两次采样之间没有新混控版本时，Logger 刷新测量和状态，保留命令并将 `dt` 记为 0。此时测量用于观察当前状态，不能据此反推保持中的旧命令。无卡或暂停写卡时仍更新数传和诊断快照。HIL 在已提交的仿真步上每 20 ms 采样一次，沿用该步虚拟混控的输入。HIL 公共列 `current_time` 和 `dt` 分别取仿真时钟和仿真步长，真实墙钟时间仍见 `hil_wall_us`。

实飞和调试固件通过 [构建脚本](../tools/teensy_debug/frame_rx.py) 在构建目录内生成 Teensy 驱动副本。SBUS、GPS 与 X6 由 UART DMA 接收，机间通信使用 CAN FD 邮箱。实飞接收分两层。

- [UART 接收](../src/system/uart_rx.cpp) 为主机 `SbusSerial`（SBUS，默认 Serial1，可选 Serial2）、Serial7（GPS 启用时）、Serial8（X6）各分配一个 eDMA 通道和 2048 字节的循环缓冲。每个端口可积压 64 条接收事件。DMA 独占读数据寄存器，空闲中断只记录位置、接收时间和硬件错误并请求任务通知。连续流每传输 128 字节还会触发进度中断。自上次事件起少于 64 字节时，进度中断不拆分普通短帧。缓冲区被覆盖时丢弃不可靠的数据，清除受影响的半帧。DMA 资源不足时保持锁定并在 USB 报错。
- [任务内组帧](../src/system/frame_rx.cpp) 由各端口的所有者处理。`Radio` 要求单次空闲边界内恰好有 25 字节。`Links` 从 CAN 邮箱读取完整帧，检查长度和载荷后按机号更新快照。`Telemetry` 处理 X6 字节及第一 USB CDC 端口的原始数据包，X6 跨空闲保留部分 COBS 帧，收到零字节后检查长度、版本和 CRC16。USB 跨包保留半行，按换行分发。USB 会话切换会隔离上次的半行。

`ImuBasedControl`、`AirspeedBasedControl` 和 `Mixer` 各自的计算期间，CAN 邮箱、UART 空闲及 DMA 进度中断仍可运行。`ControlWindow` 合并这段时间的接收通知，最外层计算结束才通知接收线程。该机制只推迟新接收事件的通知，不屏蔽系统时钟、UART 发送或其他调度来源。USB 中断优先级高于 FreeRTOS 系统调用上限，通过挂起 X6 对应的 LPUART5 中断转交任务通知，不向 X6 写入 USB 数据。

`sbus_rx_err` 累计 SBUS 硬件接收错误及缓冲覆盖事件，与接收机报告的 lost-frame 计数分开。`rx_drop(X6/USB)` 分别累计 X6 和 USB 的整行队列溢出和底层接收异常。缓冲区覆盖一次可能丢失多个数据包。

实飞数传任务通过每条链路独立的命令与回复缓冲区和参数任务通信。完整的 USB 文件命令直接交给 `Storage`，其余命令交给 `Parameters`。回复发完后再通知对应任务复用缓冲区。USB 会话变化、标定结果、已映射遥控通道的值或有效性变化，以及保存结果也会按需唤醒参数任务。遥测与参数列表可以逐帧交替发送，USB 文件数据只在 USB 发送。遥测采用 Logger 发布的快照和参数任务发布的调参快照。USB 心跳和链路统计各 1 Hz，飞行数据 5 Hz，构型正常 2 Hz、拥塞时 1 Hz。X6 心跳维持 1 Hz，DATA、CONFIG、LINK 正常分别为 10、10、5 Hz，读表或拥堵时分别为 2.5、2.5、1.25 Hz。到期的参数表回复优先于这三类消息。调试文字仅发往 USB。详见 [X6 数传](x6-radio.md)。

参数任务校验整组变更后在短临界区提交。普通改参只标记对应介质有变更。`Storage` 在最后一次变更 2 秒后取得快照并保存，失败后再等 2 秒重试。写入期间的新修改保留自己的保存期限。需要确认落盘的命令等待写入结果。

日志缓冲能容纳 16 个样本，按 50 Hz 计算，空队列可缓冲约 320 ms。队列满时 Logger 增加 `log_drops` 并继续运行。USB 文件会话开始时写完已接受的样本并刷盘，会话内暂停新日志及 SD 参数保存。按键和地面站共用 IMU 标定流程。锁定 PWM 得到确认后，默认 BMI088 每 2 ms 最多采 8 个原始样本，组内间隔 100 µs，共 12000 个。I²C 驱动每 2 ms 采 1 组，共 1500 组。按六轴均值计算零偏，Z 轴再减去 1 g。操作者负责保持水平静止。

实飞时，`Radio` 先检查 SBUS 长度和首尾字节，再检查 failsafe 标志、前四通道的 800～2200 μs 范围及 250 ms 有效期。首次收到有效输入前不归一化通道初值，手动杆量和控制目标保持初始化值。首帧后遇到无效输入或停帧时保留上次有效杆量。参数更新可以重新映射仍然有效的通道，不重复滤波。

前四通道以首个有效脉宽初始化滤波。收到 failsafe 帧后恢复，或前后两次有效收帧时间相差超过 250 ms，恢复首帧直接采用新值。其余连续输入按 30% 旧值和 70% 新值滤波。间隔取自接收时间，任务调度延迟不计入帧间隔。

`GCS TIMES id` 按需返回辅助测量和机间链路的最后有效时间，以及 SBUS 丢帧计数。每个带 lost-frame 标志的完整 SBUS 帧都计数。仅有该标志时通道照常更新，`radio_valid` 仍为真。字段定义见[地面站协议](../tools/ground_station/README.md)。

### 实飞、HIL 与 SIL 的共用范围

[主入口](../src/main.cpp) 在实飞和 HIL 固件中都启动 FreeRTOS。两种固件在[同一处](../src/tasks/freertos.cpp)创建 IMUSensor、Links、Radio、Flight Mode Manager、ImuBasedControl、AirspeedBasedControl 和 Mixer，沿用相同优先级。HIL 在会话中确定身份，仅主机按顺序调度 Radio 注入八通道值，再调度 Flight Mode Manager 更新控制快照。另有一个会话任务管理 UDP、参数配置和观测。HIL 的 `HMI` 仅在收到首次混控模式或模式变化通知时更新模式灯，不轮询按键或周期刷新屏幕，仿真步进无需等待它完成。HIL 通过 `Storage` 读取启动参数，并在仿真允许写盘的窗口提交日志。SIL 在桌面上按相同事件同步调用[任务处理函数](../src/tasks/control_task.cpp)。

| 环节 | 实飞 | HIL | SIL |
| --- | --- | --- | --- |
| 时间 | 板载时钟，IMUSensor 每 2 ms 读 FIFO | 仿真每推进 2 ms 释放一轮板上任务 | 每个逻辑步同步执行各任务 |
| 测量 | BMI088 FIFO、姿态解算、接收机和空速计 | 模型注入本机姿态、角速度、空速和主机遥控量 | 同 HIL |
| 机间帧 | FlexCAN3 邮箱中断 | FlexCAN3 邮箱，按步收发核验 | 内存 CAN 总线，同一载荷和核验流程 |
| 控制 | 当前模式的任务完成后触发 Mixer | 每步等待当前模式任务完成，混控一次 | 同步执行相同的控制和混控 |
| 输出 | FlexPWM 200 Hz | 只回传虚拟 PWM | 只回传虚拟 PWM |

三者共用角速度滤波与角加速度估计、模式和目标、数据快照、编队触发条件、控制器、混控分配、PWM 映射和限幅。仿真每步提供一组状态，滤波按 500 Hz 推进，无法验证 2000 Hz 原始陀螺仪采集、FIFO 溢出或姿态解算。空速平均每 5 ms 采集并滤波，每 20 ms 发布一次。2 ms 仿真步长下按 6 ms、4 ms 交替采样。实飞和仿真的机间帧格式一致，仿真每步上行状态并下发指令。

[仿真运行流程](../src/hil/hil_runtime.cpp) 使用锁步协议。PREPARE 更新本机测量，随后各从机广播状态，全体核验。主机 RUN 生成命令并逐机下发。从机在上级命令核验后执行本机 RUN。每个节点在 RUN 时只发布一次控制快照。COMMIT 确认该步，重复请求由会话缓存应答。开始新会话时统一清空发布版本、模式状态、两侧首次接收标志和控制器历史。

HIL 和 SIL 每步注入一次遥控量，每步生成一组虚拟 PWM 和一版机间指令。实飞主机手动模式的更新频率取决于接收机。协议要求的CAN 帧缺失时仍由会话层报告超时或校验错误。仿真的 2 ms 是逻辑步长，不能用它推断实板的控制耗时或调度抖动。

## 兼容性边界

- 参数仅支持共享文本 `COFLY_PARAMS_V8`，USB 响应前缀为 `@COFLY`。旧格式恢复规则见 [存储迁移](parameter-storage.md#格式与介质迁移)。
- CAN FD 指令帧 32 B，状态帧 24 B（三机加上 IBS 数据为 32 B），实飞日志同步帧 8 B。角度用 rad，角速度用 rad/s。各机使用同一版固件，详见[机间通讯模块](../src/links/README.md)。
- 执行器锁定、最终限幅和升级时的升降舵方向参数调整统一在 [固件指南](firmware-guide.md) 维护。
- 目标需求与尚待闭环的问题见 [软件需求](requirements.md)；需求条目和历史检查均不等同于当前实现已通过验收。

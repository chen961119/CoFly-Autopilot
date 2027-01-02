# 按线程读飞控源码

[tasks/](tasks/) 只放线程入口、启动与调度相关代码。所有 `*_task.cpp` 都在这一层，打开文件后的第一个函数定义就是 `FlightTasks::任务名()`。算法、驱动、协议和存储实现放在 `src/` 下各自的功能目录。

以 ImuBasedControl 为例，按需要选择入口。

| 要读的内容 | 文件 |
| --- | --- |
| 一轮工作怎样组织 | [tasks/control_task.cpp](tasks/control_task.cpp) |
| 手动与增稳分支、外环与内环的计算顺序 | [control/control_pipeline.cpp](control/control_pipeline.cpp) |
| 跨线程输入、输出和版本检查 | [control/control_snapshots.cpp](control/control_snapshots.cpp) |
| 各控制器的实现 | [control/](control/) |
| 任务何时运行以及完成后通知谁 | [tasks/freertos.cpp](tasks/freertos.cpp) |

## 一次控制怎样完成

~~~text
IMUSensor      → 锁存本机测量、目标和邻机状态 → ImuBasedControl → Mixer → PWM 和下行指令
Radio          → Flight Mode Manager → 更新下一轮可用的模式和目标
Links          → 更新下一轮可用的邻机状态和上级指令
AirspeedSensor → AirspeedBasedControl → 更新 Mixer 可用的基础油门
~~~

1. [IMUSensor](tasks/imu_task.cpp) 处理一批样本。控制允许且有新陀螺仪数据时，`publishImuWork()` 把这次测量、目标和邻机状态存成同一份输入。等待中的旧输入由新输入覆盖。
2. [ImuBasedControl](tasks/control_task.cpp) 通过 `take()` 取一次输入，再调用 [computeControl()](control/control_pipeline.cpp)。增稳分支依次运行 `runOuterLoops()` 和 `runRateLoops()`。手动分支更新滚转测量。两条路径最后更新阻尼并通过 `publish()` 提交整轮结果。
3. [快照读写](control/control_snapshots.cpp) 在取输入和交结果时各核对一次飞行模式版本。前一次防止使用切换前的输入，后一次防止计算中途切换模式后提交旧结果。控制器计算在临界区外完成。
4. 成功发布才通知 [Mixer](tasks/mixer_task.cpp)。[mixLatestControls()](mixer/mix_controls.h) 读取完整结果与最新基础油门，[混控实现](mixer/mix_controls.cpp) 生成本机和从机指令。独立锁定请求可单独唤醒 Mixer。

多机主机首次收到左右两侧有效状态后，可以重复使用最近的状态。单机无需邻机数据也能执行滚转。判断某侧本轮有没有收到新状态帧时，查看 [Links](tasks/links_task.cpp) 的 `sides`。

## 实飞线程索引

全部入口声明见 [flight_tasks.h](tasks/flight_tasks.h)。下表按数据流排列，优先级和外设归属见[系统架构](../docs/architecture.md#freertos-任务与数据流)。

| 线程 | 单轮入口 | 什么时候运行 | 一轮工作 | 具体实现 |
| --- | --- | --- | --- | --- |
| [Radio](tasks/radio_task.cpp#L6) | `FlightTasks::radio()` | 主机接收事件或输入到期 | 解析遥控帧，更新通道 | [radio_comm.cpp](radio/radio_comm.cpp) |
| [Flight Mode Manager](tasks/flight_mode_manager_task.cpp#L11) | `FlightTasks::flightModeManager()` | 通道或相关参数更新 | 更新模式、杆量与控制目标 | [control_modes.cpp](flight_mode_manager/control_modes.cpp) |
| [Links](tasks/links_task.cpp#L7) | `FlightTasks::links()` | CAN FD 邮箱中断、待发送或重试 | 收发机间状态和指令 | [机间链路与对时](links/README.md) |
| [IMUSensor](tasks/imu_task.cpp#L13) | `FlightTasks::imu()` | 每 2 ms | 采集、滤波、估计姿态并发布控制输入 | [imu_filter.cpp](imu/imu_filter.cpp) |
| [ImuBasedControl](tasks/control_task.cpp#L6) | `FlightTasks::control()` | 新 IMU 输入 | 计算手动或增稳结果 | [control_pipeline.cpp](control/control_pipeline.cpp) |
| [AirspeedSensor](tasks/air_sensor_task.cpp#L8) | `FlightTasks::airSensor()` | 每 5 ms | 读取压力，主机滤波并以 50 Hz 发布 | [airspeed_sampling.cpp](air_sensor/airspeed_sampling.cpp) |
| [AirspeedBasedControl](tasks/airspeed_task.cpp#L6) | `FlightTasks::airspeed()` | 新空速结果 | 计算控速油门或直通油门 | [throttle_controller.cpp](airspeed/throttle_controller.cpp) |
| [Mixer](tasks/mixer_task.cpp#L16) | `FlightTasks::mixer()` | 控制结果或锁定请求 | 混控、映射、写执行器，按需下发指令 | [mix_controls.cpp](mixer/mix_controls.cpp) |
| [Rotate](tasks/rotate_task.cpp#L8) | `FlightTasks::rotate()` | 每 2 ms | 采集转角、处理归零 | [sensor_processing.cpp](sensors/sensor_processing.cpp) |
| [GPS](tasks/gps_task.cpp) | `FlightTasks::gps()` | 串口接收或配置、断流时限 | 识别 M8N、解析 NAV-PVT、检查质量和滤波 | [驱动](gps/gps.cpp)、[滤波](gps/gps_filter.cpp) |
| [HMI](tasks/hmi_task.cpp#L10) | `FlightTasks::hmi()` | 每 2 ms | 双键菜单、模式灯和 OLED 按需传输 | [按键与菜单](hmi/status_menu.cpp)、[显示值](hmi/status_page.cpp)、[绘制](hmi/oled_view.cpp)、[分段传输](hmi/human_interface.cpp) |
| [Telemetry](tasks/telemetry_task.cpp#L9) | `FlightTasks::telemetry()` | 收发事件或发送时限 | 处理 USB、X6 通讯与诊断输出 | [telemetry.cpp](telemetry/telemetry.cpp) |
| [Parameters](tasks/parameters_task.cpp#L9) | `FlightTasks::parameters()` | 收到请求 | 处理内存参数、标定提交与遥控调参 | [parameter_service.cpp](parameters/parameter_service.cpp) |
| [Logger](tasks/logger_task.cpp#L16) | `FlightTasks::logger()` | 每 20 ms | 采集快照，按需将样本送入日志队列 | [flight_service_sample.cpp](logger/flight_service_sample.cpp) |
| [Storage](tasks/storage_task.cpp#L9) | `FlightTasks::storage()` | 日志、文件请求或保存期限 | 独占 SD 和 EEPROM，处理日志写入及参数保存 | [flight_log.cpp](storage/flight_log.cpp)、[parameter_storage.cpp](storage/parameter_storage.cpp) |

按设备和身份创建任务。从机省略 Radio 和 Flight Mode Manager，未检测到的空速计和转角传感器省略对应采集任务。

## 修改入口

- [main.cpp](main.cpp) 启动调度器。[startup.cpp](tasks/startup.cpp) 编排硬件和控制状态初始化。[freertos.cpp](tasks/freertos.cpp) 的 `startupTask()` 按顺序创建各线程。
- `tasks/freertos.cpp` 集中处理栈、优先级、周期等待、通知、中断唤醒、队列和互斥。业务代码通过[调度通知](tasks/scheduler.h)、[共享状态保护](tasks/shared_state.h)和[存储队列](tasks/storage_queue.h)与其他线程协作。[内核配置覆盖](tasks/freertos_config_override.h) 由 PlatformIO 同时提供给内核和应用。
- [config](config) 管硬件配置和飞机身份。[system](system) 管时钟、锁定、重启及串口接收。[sensors](sensors) 提供多个任务共用的测量和标定接口。[diagnostics](diagnostics) 提供调试和时间轴记录。
- [HIL](hil) 在板上复用 FreeRTOS 调度，通过仿真步进唤醒工作线程。SIL 直接同步调用共享计算函数。实飞和调试构建排除 `hil/`，配置见[构建说明](../tools/teensy_hitl/README.md#板端源码和专用库)。
- 新的入口放在 `tasks/`，具体实现放入对应功能目录，头文件路径从 `src` 起算。变更实飞与仿真共用的源文件时，一并检查 [SIL 构建](../tools/teensy_hitl/host/sil/build.py) 和 [回放构建](../tools/testing/rtos_replay/run.py)。

## 统一惯性测量接口

`sensors/sensor_processing.h` 提供 `ang_vel[3]`（采集角速度）和 `ang_vel_filtered[3]`（所有控制器共用的角速度反馈），单位均为 rad/s。默认配置下，BMI088 在 2000 Hz 原始采样率下对每轴做 40 Hz 二阶低通滤波，每批处理完后发布结果。`ang_acc[3]` 由相邻的 `ang_vel_filtered` 样本差分，再经角加速度低通得到，单位为 rad/s²。`acc[3]` 单位为 m/s²。数组按 X/Y/Z 排列。`imu/filters.h` 提供 `att[3]`（rad，滚转/俯仰/偏航）和 `quat[4]`，按 W/X/Y/Z 排列，沿用现有姿态算法约定。所选 IMU 的安装轴映射在传感器层完成，控制与日志共用同一套轴向约定。

默认配置下，`IMUSensor` 每 2 ms 通过 SPI 读取 BMI088 两路 FIFO 当时已有的全部样本，完成滤波、姿态和角加速度估计，再发布快照。由本机 IMUSensor 触发 `ImuBasedControl`。增稳时先计算所有角度外环，再计算角速度内环。从机每次有效 IMU 发布都触发状态上行，每机目标 500 Hz。编队滚转首次等左右侧都有有效状态，此后每批都用两侧最新快照。详见[任务与数据流](../docs/architecture.md#freertos-任务与数据流)。

从机广播滤波后的三个机体系角速度，机间数组 `ang_vel_B[3]` 至 `ang_vel_G[3]` 均保存 p、q、r，现有滚转控制器仍读取第 0 轴。SD 日志使用 `ang_vel[i]` 和 `ang_vel_filtered[i]` 记录本机滤波前后的角速度，并记录 `ang_acc[i]`、`acc[i]` 和 `quat[i]`。

SD 日志中的姿态列使用 `att[i]`。跨版本解析日志时按列名读取。

## 模式、控制目标与单位

主机目标由 Flight Mode Manager 调用 `readControlIntent()` 计算，Mixer 锁存到全局 `targets`；主混控设置 `slaveTargets[]`，等效滚转内处理可选的构型与俯仰修正，`generateSlaveCommand()` 再对 `commands.slaves[]` 叠加刹车并整理发送命令，路由包装结构已删除。`ControlCycleOutput commands` 仅含作动器结果，通信命令保存在独立的 `slaveCommands[]`。`readControlIntent()` 更新各机的俯仰算法选择，并仅在主机设置遥控模式、策略、构型系数和刹车开关，控制器状态重置由各角色的 `run*Controller()` 处理。

所有模式下 `targets.roll/pitch` 均为角度目标（rad），`targets.yawRate` 为偏航角速度目标（rad/s），`targets.throttle` 为 0～1。主机每周期将遥控输入换算为上述目标，切换模式不改变单位。手动直通输入另存为 `manual_input[4]`，顺序为 `[roll, pitch, throttle, yaw]`；roll/pitch/yaw 为 -1～1，throttle 为 0～1。手动混控及从机命令中的手动滚转贡献读取 `manual_input`，物理角度目标仍读取 `targets`。从机俯仰目标使用 rad，需要度制的调用位置直接使用 `Units::toDegrees()`。日志分别记录 `manual_input` 与 `targets`。

## 偏航、滚转与构型

偏航角速度控制器为 `control/yaw_rate_pid/yaw_rate_pid_controller.h/.cpp` 中的 `YawRatePidController`，实例为 `controllers.yawRate`，结果为 `yawRateControlOutput`。内部增益使用 `Kp_yaw_rate` / `Ki_yaw_rate` / `Kd_yaw_rate`，最大角速度使用 `maxYawRate`；SD 和地面站参数键保留 `Kp_yaw` / `Ki_yaw` / `Kd_yaw` / `maxYaw`，继续兼容已保存的参数。

多机增稳滚转由主机 `roll_controller` 选择。默认 0 使用整机等效 PID，1 使用[分段 PID](../docs/segmented-roll.md)，三机还支持 2 使用[增量式反步法](../docs/roll-ibs.md)。[主机混控入口](mixer/common_master_mixer.cpp) 每拍只调用所选模式的分配器，将返回的 `RollAllocation` 交给 `mixCommonAilerons()` 合成副翼指令。IBS 的两级跟踪微分器位于[独立指令模型目录](control/command_model/)。

主机每周期根据 CH1 和 SD 参数 `configurationAngle`（度，默认 0）生成 `targets.segmentedRoll[]`。左段目标为整机滚转加偏置，右段减偏置，正值表示上反。各段独立跟踪绝对滚转角，CH5～8 默认均未分配，可将任意一路映射到 `configurationAngle`。三机整机滚转为 0、参数为 5 时，BA、AC 目标为 +5°、−5°。

仅等效滚转 PID 使用 `targets.configuration[]` 保存子机减父机的相对滚转角目标，左右取正负偏置。等效滚转控制器内部的构型 PID 输出系数 `configurationControlScale` 默认 0，关闭时分段偏置仍生效。分段均角和机身角差的区别见[对称上反与下反](../docs/segmented-roll.md#对称上反与下反)。

## 控制输出与混控

主机 `Radio` 锁存接收机通道，`Flight Mode Manager` 只发布控制输入，从机在本机 IMUSensor 发布时锁存上级指令。`IMUSensor` 每处理完一批有效数据就唤醒 `ImuBasedControl`，按该批模式执行手动或增稳并通知 Mixer。上级指令与空速更新不会单独触发混控。每轮混控将结果写入 `control/control_output.h` 声明的全局量，混控后写入 `commands.local/slaves[]`。Logger 每 20 ms 将已混控结果及其本机、邻机测量整理成快照，供诊断、遥测和 Storage 使用。

`pitchIndiControlOutput` 直接保存角速度目标与滤波反馈、角加速度目标与实测值、命令舵偏与估计舵偏，以及有效标志和归一化 `indiOutput`，不再嵌套 `diagnostics` 或重复保存同一过程量。全局命令/估计舵偏均为 rad、下偏为正；估计值来自舵机模型，并非舵角传感器。上述字段均写入统一 SD 日志。 INDI 变量按 `theta`（俯仰角）、`q`（机体俯仰角速度）、`q_dot_ref`（虚拟控制量/目标角加速度）、`delta_e`（升降舵偏角）命名，后缀和旧名对照见 [INDI 变量命名](../docs/indi-variable-naming.md)。

`ActuatorCommand` 的副翼和升降舵均为下偏正的归一化舵面偏移。手动/PID/INDI 的俯仰控制量统一为抬头正，在主/从俯仰分配入口取负，转换为下偏正的舵面量；通信与融合原样传递该舵面坐标。INDI 内部的舵偏与舵机模型仍为下偏正，仅发布的 `indiOutput` 在 PWM 逆映射后取负。俯仰角目标仍抬头为正，最终 rev 只适配各机安装方向。

`readControlIntent()` 从本机遥控或上级命令提取模式和目标，`latchControlIntent()` 在混控时锁存。主从机的滚转阻尼均在当前模式任务中计算。从机通过 `mixSlaveCommands()` 和 `fuseSlaveCommands()` 合并本机与上级贡献。

编队主机用同一份三方快照计算滚转和构型，两项结果共同发布。单侧中断时沿用该侧最新测量，另一侧更新继续触发计算。单机和从机只刷新构型测量。

俯仰 PID 在 `updateAttitude()` 中发布角速度目标，在 `updateRate()` 中发布内环输出。`AirspeedSensor` 以 200 Hz 采集并滤波，50 Hz 发布结果。`AirspeedBasedControl` 受发布事件触发，完成 PI 或直通回退，`Mixer` 读取最新基础油门，见[简单空速控制](../docs/airspeed-control.md)。INDI 在 `updateAttitude()` 中生成角速度目标，`updateRate()` 推进舵机估计并生成 `indiOutput`，控制器内部保留物理 PWM 命令和延迟队列，出口按通道映射逆变换后取负，主/从 mixer 再取负使用。模式 0 下 `indiOutput` 为抬头正、配平为零的控制量；日志中的该字段相对旧版反号，舵偏字段与实际 PWM 保持原方向。命令范围统一使用通道3上下限；计算、接口和模型限制见 [俯仰 INDI](../docs/indi-variable-naming.md)。

## 模式切换和积分复位

飞行模式切换时，`modeEpoch`、`pitchEpoch`、`rollEpoch` 和 `throttleEpoch` 同时递增。各环重启的首拍积分为零。仅切换 PID 和 INDI 时只递增 `pitchEpoch`。仅切换滚转算法时只递增 `rollEpoch`。等效滚转再次启用时重置构型积分。俯仰 PID 首次启用或重新启用时，以当前角速度误差初始化微分历史，首拍微分为零。Mixer 用俯仰和滚转版本号设置 `controlModeChanged`，飞行模式或任一算法发生变化时标记本轮混控。日志按自身频率采样，可能漏掉单拍标记。将[对应的积分增益](../docs/control-architecture.md#各环积分增益)设为 0 即可单独关闭该环积分，并在该环下次更新时清除积分历史。

全局物理量的 SI 单位、命名迁移、兼容边界与逐处验证见 [全局变量 SI 迁移报告](../docs/global-si-migration.md)。日志直接记录 SI 物理量；时间与 PWM 单位保持原约定。

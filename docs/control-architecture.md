# 控制架构

查看[三机控制与混控信号图](controls/README.md)，包括飞行模式、各控制器内外环、三机副翼分配和 PWM 输出。图中数值来自当前柔性三机 SIL 参数文件。

三机主机还可选择 `roll_controller=2` 使用[分段增量式反步法](roll-ibs.md)。[指令模型](../src/control/command_model/) 独立于 [IBS 控制器](../src/control/roll_ibs/)，后者每拍完成两个区段的角度、速率和增量计算，交给[专用分配器](../src/mixer/ibs_master_mixer.cpp)转换为三机同向副翼贡献。

多机增稳默认使用等效滚转 PID。主机选择 `roll_controller=1` 时，[分段滚转 PID](segmented-roll.md) 复用原增益，每段独立计算。每段的 PID 输出只分配给该段两端机身的四片副翼，共享机身逐片叠加两段贡献。分段模式下各机跟踪共同俯仰指令。

[ImuBasedControl](../src/control/) 的顶层保留计算流程、快照、控制器实例和公共数据类型。模式选择见 [Flight Mode Manager](../src/flight_mode_manager/)，油门计算见 [AirspeedBasedControl](../src/airspeed/)。控制器按功能放在 `equivalent_roll/`、`segmented_roll/`、`roll_damping/`、`pitch_pid/`、`pitch_indi/`和 `yaw_rate_pid/`。`roll_common/` 提供滚转反馈和滚转输出滤波。俯仰 PID 和各路滚转 PID 复用 [CascadePid](../src/control/cascade_pid.h)，俯仰 PID 和 INDI 复用 [机体角速度换算](../src/control/pitch_common/pitch_kinematics.h)。等效滚转 PID 内部计算构型闭环并在等效分配中加入修正。分段 PID 与 IBS 只使用两段目标偏置，保留相邻角差与角速度差测量供记录。

## 主从流程

A 主机（含单机配置）负责整体滚转、偏航角速度、油门、构型及本机俯仰；B～G 从机负责本机俯仰及本机副翼交联/阻尼。[FlightTasks::control()](../src/tasks/control_task.cpp) 调用 [computeControl()](../src/control/control_pipeline.cpp) 按当前模式计算，通过[控制快照](../src/control/control_snapshots.cpp)发布完整结果。详细优先级与触发条件见[任务与数据流](architecture.md#freertos-任务与数据流)。

```text
本机 IMUSensor（约 500 Hz）→ 锁存测量、模式、目标和邻机快照 → ImuBasedControl
增稳    ImuBasedControl 的增稳分支
          ├─ 先算外环，生成俯仰和滚转角速度目标（等效 PID 可附加相对角速度目标）
          └─ 再算内环，完成俯仰、所选滚转算法、偏航及本机阻尼
主机    Radio → Flight Mode Manager → 统一发布模式、手动杆量和增稳目标
手动    ImuBasedControl 的手动分支 → 直通和本机阻尼
空速    AirspeedSensor（200 Hz 采集、判定有效性、低通）→ 50 Hz 发布 → AirspeedBasedControl（含无效事件）→ 发布 PI 或直通油门
机间    任一侧完整有效帧 → 更新缓存，由 IMUSensor 在下一批采样时锁存

ImuBasedControl 完成 → Mixer
  主机 → 读取最新基础油门 → mixMasterCommands() → generateSlaveCommand() → 通知 Links 下发
         ├─ mixCommonChannels()
         ├─ mixEquivalentRoll() 或 mixSegmentedRoll() → RollAllocation
         └─ mixCommonAilerons()
  从机 → mixSlaveCommands() → fuseSlaveCommands()
  本机输出 → PWM 映射与锁定检查 → FlexPWM 200 Hz
```

| 阶段 | 文件 | 输入 → 输出 |
| --- | --- | --- |
| 模式与主机目标 | `src/flight_mode_manager/control_modes.cpp` | 遥控或接收命令 → 模式、`targets`、上级贡献 |
| 主机控制 | `src/control/master_controller.cpp` | 目标与测量 → 各控制器输出 |
| 等效滚转 | `src/control/equivalent_roll/equivalent_roll_controller.cpp` | 整机目标、构型目标及反馈 → 等效滚转和构型输出 |
| 分段滚转 | `src/control/segmented_roll/segmented_roll_controller.cpp` | 各段目标和同一份 `RollFeedback` → `segmentedRollControlOutput` |
| 主机公共混控 | `src/mixer/common_master_mixer.cpp` | 选择滚转分配方式，处理俯仰、油门、偏航、刹车、交联和阻尼 |
| 等效滚转分配 | `src/mixer/equivalent_master_mixer.cpp` | 整机滚转和可选构型修正 → 各机副翼及策略指定的差动油门、升降舵前馈和俯仰目标修正 |
| 分段副翼分配 | `src/mixer/segmented_master_mixer.cpp` | 各段滚转 PID 输出 → 两端机身的副翼贡献 |
| 从机目标与发送命令 | `src/mixer/command_generation.cpp` | 当周期主分配及 `slaveTargets[]` → `slaveCommands[]` |
| 本机俯仰 | `src/control/control_pipeline.cpp` | 本机俯仰目标与测量 → PID 或 INDI 输出 |
| 从机分配 | `src/mixer/slave_mixer.cpp` | 本机俯仰或手动贡献 → 本机交联/阻尼与闭环贡献 |
| 从机融合 | `src/mixer/command_fusion.cpp` | 本机贡献 + 上级贡献 → 最终逻辑指令 |

角度阈值、角速度限值和积分限幅等常量用 `Units::toRadians(原度数)` 表达，保留其物理含义；常量换算不改变控制器内部弧度运算。控制器内部的角度、角速度、角加速度和误差积分均采用 rad、rad/s、rad/s² 及其时间积分，直接读取 SI 目标与测量。旧 30 和 0.01 等比例已合入现有增益，当前参数直接按弧度单位读取，不兼容或自动换算旧度制参数；遥控显示参数 maxRoll/maxPitch/maxYawRate 与 Trim_pitch_angle 仍在目标生成边界由度转换为弧度，与既有偏航控制一致。控制器按类封装，`controller_instances.cpp` 持有每块飞控的一套实例；积分、滤波历史和 INDI 延迟队列归对应对象。模式由 `control_modes.h/.cpp` 管理，输出由 `control_output.h/.cpp` 发布，层间类型定义在 `control_types.h`。

## 姿态、角速度与控制任务的触发关系

实飞 BMI088 配置下，采样、滤波和控制有不同的时间尺度。表中频率来自代码配置，实际更新次数还取决于 FIFO、调度和有效输入。

| 步骤 | CoFly 的执行方式 |
| --- | --- |
| 采集 | [IMUSensor 任务](../src/tasks/imu_task.cpp) 每 2 ms 读取一批 FIFO。陀螺仪标称 2000 Hz，加速度计 1600 Hz。仅有加速度样本时处理加速度，不推进姿态积分，也不触发控制。 |
| 姿态 | [filterBatch](../src/imu/imu_filter.cpp) 逐个陀螺样本推进 Madgwick，用校偏角速度和可用的 100 Hz 低通加速度更新四元数及欧拉角。 |
| 控制反馈 | 同批校偏角速度经机体系映射和 [40 Hz 二阶低通](../src/imu/filters.cpp) 得到角速度反馈。再逐样本差分，按 X/Y/Z 经过 [100/20/100 Hz 低通与限幅](../src/sensors/sensor_processing.cpp) 得到角加速度。40 Hz 低通位于控制反馈支路。 |
| 发布 | 控制允许且本批有新陀螺样本时，[publishImuWork](../src/control/control_snapshots.cpp) 每批发布一次 `pendingImu`，同时冻结姿态、角速度、角加速度、控制意图和邻机数据。待取快照可以被新批次覆盖。 |
| 控制 | 增稳时 [ImuBasedControl](../src/control/control_pipeline.cpp) 对同一份输入顺序执行外环和内环，正常约 500 Hz。俯仰 PID 和 INDI 分两步更新，三机 [滚转 IBS](../src/control/roll_ibs/roll_ibs_controller.cpp) 在一次 update 内完成两级控制和分配。 |

以 PX4 主分支固定翼增稳为参照，常用 EKF2 路径与角速度反馈路径可以分别发布。两条路径的数据都来自惯性传感器。模块可以共用工作队列，各自通过消息回调唤醒。

- [EKF2](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF2.cpp) 用积分 IMU 数据推进估计，输出预测器提供当前姿态。单实例直接发布 `vehicle_attitude`，多实例经 [EKF2Selector](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF2Selector.cpp) 选择。[固定翼姿态控制器](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/fw_att_control/FixedwingAttitudeControl.cpp) 随姿态更新生成 `vehicle_rates_setpoint`。
- [VehicleAngularVelocity](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp) 对陀螺数据做按配置启用的陷波、低通、差分和导数低通。角速度与角加速度在同一条 `vehicle_angular_velocity` 消息中发布。[固定翼角速度控制器](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/fw_rate_control/FixedwingRateControl.cpp) 随该消息更新，使用最近的速率目标。两个控制器都设有 20 ms 超时调度，正常频率由各自的数据更新决定。

### ControllerInstances 的用途

[ControllerInstances](../src/control/controller_instances.h) 集中存放每块飞控的八个控制器对象。[controlControllers()](../src/control/controller_instances.cpp) 返回同一个函数静态实例的引用。ImuBasedControl 使用其中七个姿态、速率和阻尼控制器，AirspeedBasedControl 使用 throttle。各对象跨拍保存积分、滤波、舵机模型等历史，实际成员因算法而异。启动或仿真会话调用 `resetControlPipeline()` 时整组复位。任务通知和输入输出快照分别由 FreeRTOS 调度代码和 ControlSnapshots 管理。

## 目标与结果接口

| 对象 | 含义与尺度 |
| --- | --- |
| `targets` / `ControlTargets` | 所有模式下 roll/pitch 为 rad、yawRate 为 rad/s、throttle 为 0～1 |
| `manual_input[0..3]` | 主机遥控直通输入，顺序为 roll/pitch/throttle/yaw；roll/pitch/yaw 为 -1～1，throttle 为 0～1 |
| `targets.segmentedRoll[6]` | 各段绝对滚转角目标，rad，顺序 BA、AC、DB、CE、FD、EG |
| `targets.configuration[6]` | 等效 PID 使用的相邻机身滚转角差目标，rad，顺序 AB、AC、BD、CE、DF、EG |
| `slaveTargets[0..5]` | B～G 的俯仰角目标，始终为 rad；A 单独存储 |
| `commands.local` / `commands.slaves[0..5]` | 本机和 B～G 的 `ActuatorCommand`，五路逻辑控制偏移 |
| `slaveCommands[]` / `slaveCommand` | 待发送/接收的模式、俯仰算法、俯仰目标及 `masterContribution` |
| `ActuatorOutput[0..4]` | 最终物理 PWM，顺序为副翼1、副翼2、升降舵、油门、方向舵 |

`ControlTargets` 只保存目标；模式、策略和刹车开关独立存储。主机公共混控先初始化当周期从机俯仰目标。三机等效增稳在 `mixEquivalentRoll()` 内完成构型分配及策略 2、3 的附加俯仰目标。`generateSlaveCommand()` 再叠加从机刹车偏置并整理发送命令。旧的手动副翼到升降舵反向交联已停用。

舵面采用名义 -1～1、油门采用 0～1。混控末尾不再统一乘 2/5，等效滚转内部的滚转和构型归一化换算、俯仰 PID 的 5 倍补偿、阻尼补偿均已合入现有控制参数。以提交 528c840 为物理输出基准：同一控制作用下，PID 副翼主分配、升降舵、阻尼、交联、前馈、刹车和油门保持原 PWM。原版 tag 0.1 的副翼在 1000*u 后另乘 0.4，因此不是 1000 μs/u，而是 400 μs/u；现有 200 μs 行程下的 2 倍换算已经等效，不再额外增强 2.5 倍。核对方法见 [控制输出等效核对](control-output-equivalence.md)。

主从 mixer 直接使用 PID/INDI 的升降舵输出，不对选用结果再次放大，融合只相加。从机交联仍只使用本机俯仰贡献，不包含上级前馈。INDI 的物理 PWM 逆映射本身已经匹配执行器行程，不额外乘 2/5；按明确选择，增稳 PID/INDI 统一使用等效滚转中滚转和构型输出的同一副翼尺度，INDI 分配入口不再减半；相较 528c840，INDI 模式的滚转/构型副翼主分配贡献变为 2 倍。该变化不放大升降舵 INDI、本机交联、阻尼、刹车或差动油门，最终仍受物理行程限幅。

俯仰直接读取 `targets.pitch`，没有 mixer 反馈到下一周期的中央机俯仰修正缓存。偏航为机体 Z 轴角速度闭环：`YawRatePidController` 接收 rad/s 目标和 rad 滚转/俯仰目标，协调转弯项为 `g/V_cruise*tan(rollTarget)*cos(pitchTarget)`，叠加后与 `ang_vel_filtered[2]` 比较。FF、P、I、D 各自乘增益后直接相加，不再整体乘 0.573；I 项更新为 `I_prev + Ki*error*dt`，再限幅至 `±i_limit_yaw_rate`。发布 `yawRateControlOutput.pidOutput` 以及 `proportionalTerm`、`integralTerm`、`derivativeTerm`、`feedforwardTerm`，后四项之和等于总输出，未启用时五项均为 0，全部进入 SD 日志。内部增益使用 `Kp_yaw_rate` 等名称，持久化键保留旧名称。实装偏航使用油门差动，rudder 字段继续保留在通用五路接口中。

## 模式、策略和状态

固件默认关闭空速闭环。启用 `airspeed_control_enabled` 后，A 主机在增稳模式下使用空速低通与 PI 调节基础油门，油门杆映射目标空速。手动模式直通。原始 `airspeed` 保留，反馈有效性、参数、最低杆处理和回退行为见 [简单空速控制](airspeed-control.md)。从机继续使用主机分配的油门。

仅有手动（通信编码 0）和增稳（编码 1）两种模式。主机使用参数 `flight_mode`，从机使用接收的 `mode`。主机 SD 参数 `pitch_controller` 选择增稳俯仰算法，0 为默认 PID，1 为 INDI。两种模式都随[机间指令](../src/links/README.md)同步选择。从机在本机 IMUSensor 发布时一并锁存算法、模式和目标。首次收到选择前沿用本机参数。实飞参数保存异步执行。

### 各环积分增益

将本机对应的 `Ki` 设为 0，该环在下一次计算时清空积分历史并停止累积。重新设为非零时从零开始。各环原有的积分限幅和抗饱和逻辑保留。

| 控制环 | 地面站和 SD 参数名 | 适用范围 |
| --- | --- | --- |
| 滚转角 | `Ki_roll_angle` | 单机、等效滚转和各段滚转共用增益 |
| 滚转角速度 | `Ki_roll_rate` | 各段分别累积误差 |
| 俯仰角 | `Ki_pitch_angle` | 各机的俯仰 PID 外环 |
| 俯仰角速度 | `Ki_pitch_rate` | 各机的俯仰 PID 内环 |
| 构型相对角速度 | `Ki_FLAP_RATE` | AB、AC、BD、CE、DF、EG 共用增益，分别累积误差 |
| 空速 | `Ki_airspeed` | 主机空速 PI，在 50 Hz 滤波结果发布时更新 |
| 偏航角速度 | `Ki_yaw` | 主机偏航 PID，固件变量为 `Ki_yaw_rate` |

俯仰 INDI 不使用表中的俯仰 PID 积分。构型外环只有比例项。`configurationControlScale` 控制整条构型通道，单独关闭构型积分时只需调整 `Ki_FLAP_RATE`。

### 模式切换与混控策略

实飞启动、HIL 和 SIL 新会话、主机回放共用 [resetControlPipeline()](../src/control/control_pipeline.cpp)。该入口只在控制任务静止时重建控制器实例、模式、输入输出快照和命令，保留参数。运行中由各控制任务在处理新快照时更新自己的历史，每次只处理受影响的控制器。

| 事件 | 重建的状态 | 继续沿用的状态 |
|---|---|---|
| 手动与增稳互切 | 各姿态控制器、六路构型和空速积分，INDI 再启用时重建延迟队列及舵机模型 | 持续有效的传感器和空速测量低通 |
| 仅切换俯仰 PID 与 INDI | 本次启用的俯仰算法 | 滚转、偏航、构型和空速 |
| 切换滚转算法 | 本次启用的滚转算法，回到等效 PID 时同时重置构型积分 | 俯仰、偏航和空速 |
| 分段反馈恢复 | 各段滚转 PID | 其他控制器 |
| 关闭再启用构型倍率 | 六路构型积分 | 其他控制器 |
| 空速开关或近零杆状态变化 | 空速积分 | 连续有效的空速低通和姿态控制器 |
| 空速反馈失效后恢复 | 空速低通及积分 | 姿态控制器 |
| 单项 `Ki` 置零 | 仅该项积分清零，恢复增益后按当前误差重新累积 | 其他积分、差分与滤波历史 |

`modeEpoch`、`pitchEpoch`、`rollEpoch` 和 `throttleEpoch` 分别记录飞行模式、俯仰、滚转和油门控制状态的变化。即使两次 IMU 更新之间切出又切回，已发布的切换也会被对应控制器识别。控制器首次启用或重启时，首拍 I 项为零，下一拍再按自己的采样间隔累加。滚转阻尼只用当前角速度，没有积分和历史。

滚转和俯仰 PID 用本拍限幅后的角速度目标初始化外环低通。滚转、俯仰和偏航的首拍角速度误差作为差分起点，D 项为零。滚转输出低通直接使用本拍 PID 输出，输出导数的低通从第一对连续输出的真实差分开始。滚转、俯仰 INDI 和空速共用[一阶低通与差分实现](../src/control/control_filters.h)，各通道独立存储历史。分段反馈恢复时，每段也按此规则重新起步。手动不运行俯仰闭环，INDI 模式不运行俯仰 PID。

主机当前固定 `mixerStrategyCommand=1`。主机由 `flight_mode` 选择手动（0，默认）或增稳（1），从机跟随主机。CH5～8 默认无映射，可在地面站遥控器页绑定该参数或其他可调参数。`brake_enabled` 为主机刹车开关，默认 0，设为 1 启用。主机参数 `configurationAngle` 默认 0°，转换为弧度后，左段目标为整机滚转加该角，右段为整机滚转减该角。仅等效滚转 PID 以左正右负的偏置为相邻机身角差目标。`configurationControlScale` 默认 0，关闭时清除构型积分、速率指令和输出，分段角偏置仍生效。构型测量使用相邻 IMU 滚转差，MT6701 只用于测量记录，见 [固件指南](firmware-guide.md#传感器与统一测量接口)。

刹车启用时，主机在本机及各从机的两路副翼指令上分别叠加 `brake_aileron_offset`。该 SD 参数位于 Control 组，默认 0.2、允许 0～1，修改主机参数后下一周期生效；设为 0 可取消刹车偏置。数值是下偏为正的归一化偏置，不是 PWM 限幅或固定微秒量，实际 PWM 变化由各机的 min/trim/max、rev 和原有指令决定。最终输出仍使用原有 PWM 限幅。从机接收已包含刹车偏置的分配结果，不再叠加本机参数。

## 逻辑坐标、交联与融合

`ActuatorCommand` 不含本机 PWM 参数；当前舵面命令为 -1～1，油门命令为 0～1。五路均直接调用同一个 PWM 映射函数，mode=0 接收 -1～1，将 -1/0/+1 映射到 min/trim/max；mode=1 接收 0～1，将 0/0.5/1 映射到 min/两端中点/max，trim 仅为安全位置。调用方必须匹配模式的输入范围，因此当前舵面使用 mode=0、油门使用 mode=1；映射函数不再单独识别油门或转换范围。融合结果允许超出标准范围，最终在物理 PWM 层限幅。副翼和升降舵均以下偏为正。手动俯仰、PID 和 INDI 统一以抬头控制作用为正，在主/从 mixer 选用结果时取反。INDI 内部仍以下偏正计算舵偏与 PWM，仅在出口逆映射后取负；交联、前馈、通信及融合的方向均不变。模式 1 的 INDI 出口取负后为 -1～0、中点为 -0.5，不具备有符号俯仰控制量语义；当前升降舵控制与混控应保持 mode=0。

主从机各自使用本机 SD 参数 `elevator_aileron_gain`，向两路副翼叠加 `gain * elevator`。该参数位于 Control 组，默认 -0.05、范围 -1～1，默认等效于 `-elevator/20`；0 关闭交联，负值反向、正值同向，均采用下偏正的舵面坐标。主机第一路另加滚转阻尼，第二路减阻尼；从机两路均另加滚转阻尼。两者的阻尼分配不同，不能把 PWM 同号直接解释为舵面同向。

手动子机升降舵直接使用主机下发的完整升降舵指令。从机手动副翼补偿使用收到的完整手动升降舵贡献；增稳时使用本机选中的俯仰闭环贡献，不包含主机升降舵前馈。

| 从机路径 | 上级 `masterContribution.elevator` | 本机 elevator 贡献 | 融合结果 |
| --- | --- | --- | --- |
| 手动 | 完整手动指令 | 0 | 上级手动指令 |
| 增稳 PID | 主机前馈 | `-pitchPidControlOutput.pidOutput` | 本机闭环 + 前馈 |
| 增稳 INDI | 主机前馈 | `-pitchIndiControlOutput.indiOutput` | 本机闭环 + 前馈 |

副翼、油门、方向舵同样通过加法融合。融合函数只相加，不再运行控制律、交联或 PWM 映射。三机策略 3 的升降舵前馈按新的滚转输出尺度直接计算：B 为 `(-100R-5Rdot)/200`（PID）或 `(-100R-5Rdot)/1000`（INDI），C 取反；R 为当前滚转低通输出，已为原 0.01 控制律输出的 2 倍。这样保留提交 528c840 中 PID 前馈补偿 5 倍、INDI 未补偿的既有行为。策略 1/2 为 0，每周期清空分配。

## 输出、通信和限制

各节点调用 `mixAndMapControls()` 读取控制结果与该拍的本机、邻机输入，完成混控与 PWM 映射。新链路数据不会替换本拍的输入。实飞由 `applyActuatorCommands()` 执行锁定检查、限幅和本机输出。HIL/SIL 通过同一个 `finalizeActuatorPwm()` 应用虚拟锁定和限幅。主机 Mixer 在采用新控制结果时通过 `publishChildCommands()` 发布下行命令，从机 IMUSensor 通过 `publishLocalImuState()` 发布本机状态，链路任务负责组帧、发送和转发。物理映射与安全位置见 [固件指南](firmware-guide.md#执行器映射与方向迁移)。

机间传输 PWM 缩放前的 int16 定点逻辑输出，比例为 4096，范围为 `[-8,32767/4096]`；正常未饱和范围的最近整数舍入误差至多为 1/8192 逻辑量。俯仰目标按 0.001 rad 编码，48 字节命令帧须在所有节点保持同一语义，详见 [机间通讯模块](../src/links/README.md)。

当前保留首帧判断、有效帧缓存、校验和转发逻辑，没有新增命令超时后自动切换模式或覆盖输出的策略；`radioInputValid()` 仍用于原有地面站、解锁与校准入口。状态链新鲜度与本机锁定保护不能代替命令超时处理。INDI 计算和融合后舵面估计范围见 [INDI 说明](indi-variable-naming.md#模型与使用限制)；目标验收见 [软件需求](requirements.md)。

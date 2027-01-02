# 三机飞控的线程、全局变量与飞行记录

[打开可筛选的线程与变量索引](thread-dataflow.html) · [任务创建](../src/tasks/freertos.cpp) · [控制快照](../src/control/control_snapshots.cpp) · [日志取样](../src/logger/flight_service_sample.cpp) · [实飞写卡](../src/storage/flight_log.cpp)

按工作区 `teensy41` 实飞三机配置梳理。每架飞机有独立的 RAM、任务和 SD 卡。A、B、C 同名的变量是三份本地对象，只有经过 CAN 的字段才会传到别的飞机。本表区分算法计算、写入内存、取样和持久化。索引中的“写入”和“读取”指直接接触这份数据的任务，经过复制的下一跳单独列出。

## 从一帧数据看线程关系

```text
A   SBUS → Radio → FlightMgr → 本机意图
    遥控调参 → Parameters → FlightMgr
B/C CAN → Links → publishedReception.parent → IMUSensor（从机意图）
    CAN → Links → latest.sample.peers

    IMUSensor 锁存本机测量、意图和同伴状态 → pendingImu → ImuBasedControl → completed
    压差 → AirspeedSensor → pendingAirspeed → AirspeedBasedControl → throttleSnapshot
                     ↳ IMUSensor 取新鲜滤波空速供 IBS 使用

    completed + throttleSnapshot → Mixer → PWM 硬件、A 的子机命令、mixedInput
    mixedInput + 输出全局量 + 最新辅助测量、GPS、链路时间和遥控 → Logger
    Logger → latestSample → Parameters / Telemetry
           → logQueue → Storage → CSV
```

**三个容易混淆的地方**

1. `FlightMgr` 更新 A 的控制意图。`ImuBasedControl` 计算本拍各轴结果，发布到 `completed`。`Mixer` 取出后才写 `targets`、`currentFlightMode` 和各个 `…ControlOutput`。同一物理量可能经过三次复制。
2. 控速和姿态控制独立运行。实飞 Mixer 取当前可用的油门结果，无需等同一拍 AirspeedBasedControl 完成。INDI 的 `imu.localAirspeed` 通过 `freshLocalAirspeed()` 取新鲜未滤波空速，IBS 的 `rollAirspeed` 取有效且新鲜的 `pendingAirspeed.value`。日志 `airspeed` 又是 Logger 锁存的最近有效未滤波测量。
3. `Logger` 按 50 Hz 取样，`Storage` 异步写卡。日志行中的控制和测量有配对规则，但遥控、GPS、辅助测量、链路时标和油门可能有各自的时间。不能把每一行都当作同一时刻的 500 Hz 控制输入。

## 线程总表

当前工作区以 `teensy41` 为默认构建目标，编译选项为三机、BMI088 SPI、SBUS、M8N 开启、RTOS 追踪关闭。启动完成且两类辅助传感器均检出时，A 有 **15 个常驻应用任务**，B、C 各 **13 个**，全队共 **41 个**。每缺一项辅助传感器，相应飞机少一个任务。另有每板 4 个内核或 Teensy 支持任务。Startup 完成后删除自身。表内栈深单位是 32 位字，优先级数值越大越先执行。标称周期表示调度机会，不保证每次都有新数据。

|线程|优先级|栈深|创建条件|唤醒方式|主要输入|主要产出|
|---|---|---|---|---|---|---|
|Startup|9|3072|每板一次|setup 启动调度器|固件默认值、硬件探测、Storage 启动回执|队列和任务、传感器初始化、初始姿态和安全 PWM|
|IMUSensor|8|2048|各机|2 ms，FIFO 有陀螺样本才发布控制|BMI088、校准、意图、同伴状态、空速|姿态和惯导数组、pendingImu、B/C 上行状态|
|Links|8|1536|各机|CAN 通知、本机发布或待重发时 1 ms 等待|CAN 邮箱、publishedTransmission、参数发送槽|publishedReception、同伴状态、子机命令或本机状态帧、参数收件箱|
|ImuBasedControl|8|2048|各机|IMUSensor 通知，手动或增稳|pendingImu、控制参数、控制器历史|completed，成功才通知 Mixer|
|Mixer|8|2048|各机|新结果或独立锁定请求|completed、throttleSnapshot、锁定和 PWM 参数|mixedInput、各轴输出、目标与命令、PWM、A 下行、飞行时钟|
|AirspeedBasedControl|7|768|各机，缺空速计仍创建|空速发布通知，标称 50 Hz|pendingAirspeed、目标油门、自动标志和版本|throttleSnapshot，过期版本丢弃|
|Radio|4|1024|实飞仅 A|SBUS 到达或超时|DMA 字节、RC 标定值|controlRadio、原始和归一化通道、新帧标记|
|FlightMgr|4|1024|实飞仅 A|Radio 或 Parameters 通知|锁存通道、模式参数、调参状态|latest 内的 intent 和版本，必要时先请求调参|
|AirspeedSensor|3|1024|探测到 MS4525|开机校零，5 ms 采集，20 ms 发布|差压、零偏、滤波频率|published 空速部分、pendingAirspeed、读数计数|
|Rotate|3|768|探测到 MT6701|2 ms，失败后限制重试|Wire1 的角度读数、校准任务|published 角度部分、待保存零位|
|GPS|3|768|USE_GPS_M8N 开启|串口通知或接收状态机期限|UART DMA、UBX 报文|Gps::published、publishedStats|
|Logger|3|1024|实飞各机|20 ms|mixedInput、输出全局量、各传感器与 CAN|latestSample、日志队列、丢样计数|
|Parameters|2|3072|实飞各机|通知驱动|USB/X6 请求、遥控调参、校准、CAN、保存结果|运行参数、GCS 回包、同步值、保存请求|
|Telemetry|2|2048|实飞各机|USB/X6 数据、待发回包、周期期限|字节流、参数和文件回包、采样副本|通信会话、命令投递、USB/X6 发送；调试开启时 100 ms 检查|
|HMI|2|1536|实飞各机|2 ms 服务，按需刷新|按键、设备和链路状态、mixedInput.intent.mode|菜单、OLED、指示灯、锁定或校准请求|
|Storage|1|4096|各机|信号量、写卡期限或显式操作|日志队列、参数快照、文件和启动请求|SD、EEPROM、日志与文件状态、操作完成通知|
|Tmr Svc|9|384|每板内核|定时器到期或命令|定时器队列|执行定时器回调，含 1 ms MillisTimer 服务|
|EVENT|8|256|每板 Teensy 移植层|任务通知|EventResponder 待办|执行 EventResponder 回调|
|YIELD|0|384|每板 Teensy 移植层|每 10 tick|Arduino 后台事件|调用 yield()|
|IDLE|0|128|每板内核|无更高优先级就绪任务|已删除任务、空闲钩子|回收 Startup 等已删除任务资源|
|HIL|3|6144|仅 teensy41_hil|会话轮询与步进屏障|仿真状态、网络报文、虚拟参数|任务调度、虚拟输出回包、仿真记录|

应用入口见 [freertos.cpp](../src/tasks/freertos.cpp) 和 [各任务单轮函数](../src/tasks/)，内核配置见 [FreeRTOSConfig.h](../lib/freertos-teensy/src/FreeRTOSConfig.h)、[Teensy 移植层](../lib/freertos-teensy/src/portable/teensy_4.cpp) 和 [EventResponder](../lib/freertos-teensy/src/portable/event_responder_support.cpp)。`loop()` 为空。各 PID、INDI、IBS、参数同步和调试打印都是任务中的调用。

## 数据表的读法

- **整包**指接受者一次复制一个结构体。**分域**指同一对象的不同成员有不同写者，或按成员更新。**数组**指同一变量的多个元素。**散量**指独立存储的标量，同行列举仅用于阅读。**私有**包含模块内全局或函数静态对象。普通局部变量和任务栈里的常驻对象另作说明。
- **全列**对应实飞 CSV 直接字段，**部分**表示只记录部分成员或只在特定取样分支直接读取，**间接**表示仅有后级结果，**快照**表示存在服务样本中但无独立 CSV 列，**无**表示没有飞行日志字段。参数文件、EEPROM、USB、X6 和追踪文件单独说明。
- 表中 `Startup` 只列有业务含义的显式初始化。所有静态对象还会在调度前初始化。`Storage` 执行启动回调，因此开机参数恢复也算 Storage 写入。代码列使用 `src/` 下的文件名或目录；交互版可打开对应文件。相同短名要结合模块区分。

### 控制快照和计算历史

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|latest.sample.intent、automaticThrottle、modeEpoch、pitchEpoch、rollEpoch、throttleEpoch|分域|Startup、FlightMgr、IMUSensor|IMUSensor、ImuBasedControl、AirspeedBasedControl、Mixer、FlightMgr|间接|control_snapshots.cpp|A 由 FlightMgr 生成，B/C 在 IMUSensor 发布时取 parent。ImuBasedControl 和 Mixer 检查最新模式版本，AirspeedBasedControl 读油门相关字段。|
|latest.sample.peers、latest.sides|分域|Links|IMUSensor、Links|间接|control_snapshots.cpp|按收到的左右侧分别写 attitude、rollRate、pitchRate、yawRate、dynamics。IMUSensor 发布时冻结；收到过两侧和本拍新鲜是两个条件。|
|latest.sample.imu、readCycles、sampleUs、sequence、linkUs、rollAirspeed|分域|IMUSensor|IMUSensor|间接|control_snapshots.cpp|姿态反馈、采样时间和序号。linkUs 和 rollAirspeed 仅 IBS 分支更新。|
|pendingImu|整包|IMUSensor|ImuBasedControl|间接|control_snapshots.cpp|IMUSensor 整体复制 latest，通知只携带工作类别。新样本可覆盖未消费的旧样本。|
|pendingWork|散量|IMUSensor、ImuBasedControl|ImuBasedControl|无|control_snapshots.cpp|IMUSensor 写工作类别，ImuBasedControl 成功取快照后清零。|
|completed、haveResult|整包|ImuBasedControl|Mixer、ImuBasedControl|间接|control_snapshots.cpp|Outputs 含 sample、pitch、yaw、damping、roll。成功发布一次 revision 加一，Mixer 按版本去重。|
|haveInput|散量|Startup、IMUSensor|IMUSensor|无|control_snapshots.cpp|已有惯导输入时用相邻 sampleUs 算 dt。|
|haveRadio|散量|Startup、FlightMgr|FlightMgr、Startup|无|control_snapshots.cpp|A 曾有有效遥控帧，防止首帧前把归一化零映射为半油门。|
|pendingAirspeed|整包|AirspeedSensor|AirspeedBasedControl、IMUSensor、Telemetry|间接|control_snapshots.cpp|AirspeedSensor 发布完整样本，IMUSensor 及调试可继续读取。|
|airspeedPending|散量|AirspeedSensor、AirspeedBasedControl|AirspeedBasedControl|无|control_snapshots.cpp|AirspeedSensor 置位，AirspeedBasedControl 消费时只清标志。|
|throttleSnapshot|整包|AirspeedBasedControl、FlightMgr、Startup|Mixer、FlightMgr|间接|control_snapshots.cpp|AirspeedBasedControl 按 throttleEpoch 发布。A 在模式变化、直通或未闭环时也能立即写直通结果。|
|mixedInput|整包|Startup、Mixer|Mixer、Logger、HMI|部分|freertos.cpp|Mixer 取 completed.sample。Logger 用 revision 配对 imu 和 peers，HMI 只用 intent.mode。|
|state（StabilizeState）|私有|Startup、ImuBasedControl|ImuBasedControl|无|control_pipeline.cpp|previousUs、started 和三个 epoch，决定增稳积分步长及重启。|
|controlControllers()::controllers.throttle|分域|Startup、AirspeedBasedControl|AirspeedBasedControl|间接|controller_instances.cpp|AirspeedBasedControl 独占油门 PI 积分、版本和激活状态。|
|controlControllers()::controllers 的其余成员|分域|Startup、ImuBasedControl|ImuBasedControl|间接|controller_instances.cpp|pitchPid、pitchIndi、rollDamping、yawRate、equivalentRoll、segmentedRoll、rollIbs 的积分、滤波、指令模型和舵机历史。IBS 分配器虽定义在 mixer 目录，调用者是 ImuBasedControl。|

### 姿态、气压、角度和定位

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|imuAccel[3]、imuGyro[3]|数组|Startup、IMUSensor|Startup、IMUSensor|间接|imu_filter.cpp|校偏后的传感器轴量。姿态初始化和惯导解算使用，日志记录变换后的机体系量。|
|quat[4]、att[3]|数组|Startup、IMUSensor|IMUSensor、Logger、HMI|全列|filters.cpp|四元数 WXYZ、滚俯偏 rad。Startup 用重力初始化 quat，HMI 直接读 att。控制算法读冻结副本。|
|acc[3]、ang_vel[3]、ang_vel_filtered[3]、ang_acc[3]|数组|IMUSensor|IMUSensor、Logger|全列|imu_filter.cpp|机体系 m/s²、rad/s、rad/s、rad/s²。B/C 上行另取滤后角速度和滚转角加速度。|
|gyroLowpass、B_madgwick_adaptive|私有|Startup、IMUSensor|IMUSensor|无|filters.cpp|姿态权重和三轴滤波历史，base_B_madgwick 见静态来源。|
|angularAccLowpass、previousRate、havePreviousRate|私有|Startup、IMUSensor|IMUSensor|间接|sensor_processing.cpp|滤后角速度差分，低通和限幅后写 ang_acc。|
|Imu::restart、filterBatch 内 acceleration、accelPending、haveAccel、resetGyro|私有|Startup、IMUSensor|IMUSensor|无|imu_filter.cpp|FIFO 重启标记见 bmi088_fifo.cpp，其他是跨批次保留的采样状态。|
|appliedImuCalibration、imuCalibrationReady|整包|Startup、Parameters|IMUSensor、Startup、Parameters、HMI|无|sensor_processing.cpp|实际使用的校准副本及有效标志。原始校准参数另存 EEPROM。|
|detected、angleSensor、angleReadAttemptTime|分域|Startup、Rotate|Startup、Rotate、HMI、Parameters、Telemetry|无|sensor_processing.cpp|Startup 探测并锁存设备是否存在；角度设备及重试时间归 Rotate。|
|airspeedSensor、airspeedZeroReady|分域|Startup、AirspeedSensor|AirspeedSensor、IMUSensor、Parameters、HMI|无|sensor_processing.cpp|差压设备、零偏和校零状态。空速校零在 RAM，重启重新测。|
|published.airspeed、diagnostic、lastValid 的气压和空速字段|分域|Startup、AirspeedSensor|Logger、Startup、IMUSensor、Parameters、HMI|间接|sensor_processing.cpp|气压和原始空速发布区。IMUSensor 检查零偏和 100 ms 新鲜度，HMI 和 Parameters 读取时间戳。|
|published.angleDegrees、angleOk、lastValid.rotateMs|分域|Startup、Rotate|Rotate、Startup、Logger、Parameters、HMI|间接|sensor_processing.cpp|旋转角以度采集，和气压共用对象，独立更新。|
|active（AuxiliarySample）|整包|Startup、Logger|Startup、Logger、HMI|部分|sensor_processing.cpp|latchAuxiliarySensors 整体复制 published。angleOk 对应 rotateSensorValid()，压力诊断只在服务样本中。|
|airspeed、relativeAngle_raw、relativeAngle_ready|散量|Startup、Logger|Logger、HMI|全列|sensor_processing.cpp|日志旁路，HMI 直接读 airspeed。角度有效时更新原始和扣零后的 rad 值，失效时要结合有效列。|
|Gps::parser、filter、step、phase、since、attempts、rateIndex、probeSent、setupFailed、stats|私有|GPS|GPS|间接|gps.cpp|串口配置、UBX 解析、定位滤波、状态机和接收统计，消费字节发生在 GPS 任务。|
|Gps::published、Gps::publishedStats|整包|GPS|Logger、HMI、Parameters|部分|gps.cpp|Gps::read 在短临界区内复制。定位样本追加 31 列，publishedStats 是诊断信息。|

### 遥控、模式、混控与物理输出

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|sbus、pendingRadio|私有|Startup、Radio|Radio|无|radio_comm.cpp|帧解码和待锁存 ReceiverFrame。实际 DMA 存储另列。|
|controlRadio|整包|Radio|Radio、FlightMgr、Parameters、HMI、Logger|快照|radio_comm.cpp|有效性、序号、接收时间和 failsafe。超时会改变有效状态，原有杆量可保留。|
|newRadioInput|散量|Radio、FlightMgr|FlightMgr|无|radio_comm.cpp|Radio 置位，FlightMgr 通过 takeNewRadioInput 消费。|
|radio_channel1_raw … radio_channel8_raw|散量|Radio|Radio、FlightMgr、Parameters、HMI、Logger|快照|radio_comm.cpp|前四路连续帧带平滑，后四路直取。HMI 看第 1 路，调参看 5～8 路。样本名 radioRaw[8]。|
|radio_channel1_normalized … radio_channel8_normalized|散量|Radio、Parameters|FlightMgr、Parameters、Logger|全列|radio_comm.cpp|Radio 锁存更新，Parameters 改 RC 标定可重算。前四路供意图，后四路供调参检测与提交。|
|currentFlightMode、activePitchController|散量|Startup、Mixer|Mixer、Logger|全列|control_modes.cpp|已被 Mixer 接受的模式和俯仰算法。地面站参数 flight_mode 和 pitch_controller 是设置值。|
|previousFlightMode、previousPitchController、controlModeChanged|散量|Startup、Mixer|Logger|全列|control_modes.cpp|上次混控生效的模式、俯仰算法和本次切换标志。|
|lastPitchEpoch、lastRollEpoch|私有|Startup、Mixer|Mixer|间接|control_modes.cpp|用前一拍版本检测切换。|
|mixerStrategyCommand、brakeEnabled|散量|Startup、Mixer|Mixer、Logger|全列|control_modes.cpp|策略来自 intent.strategy 默认值，制动来自意图。|
|manual_input[4]|数组|Startup、Mixer|Mixer、Logger|全列|control_modes.cpp|四路直通杆量，油门改为 0～1。|
|targets|整包|Startup、Mixer|Mixer、Logger|部分|command_generation.cpp|复制 intent.targets。roll、pitch、yawRate、throttle、configuration[6] 入 CSV，segmentedRoll[6] 没有原名列。|
|slaveCommand|整包|Startup、Mixer|Mixer|间接|control_modes.cpp|B/C 取已冻结的 intent.parent，含模式、目标、主机贡献、俯仰选择和阻尼抑制。|
|slaveTargets[6]、slaveCommands[6]|分域|Startup、Mixer|Mixer|间接|command_generation.cpp|A 按 B～G 生成目标与命令并复制进发送区；B/C 更新自己的目标槽。Links 从发送副本取数。|
|equivalentRollControlOutput、segmentedRollControlOutput、rollIbsControlOutput|整包|Startup、Mixer|Mixer、Logger|全列|control_snapshots.cpp|ImuBasedControl 计算 completed.roll 的三种结果，Mixer 逐结构赋值。IBS 段为 BA、AC，舵角为 A、B、C。|
|pitchPidControlOutput、pitchIndiControlOutput|整包|Startup、Mixer|Mixer、Logger|全列|control_snapshots.cpp|ImuBasedControl 产生 completed.pitch，Mixer 根据 activePitchController 取用。delta_e_hat 是模型估计。|
|configurationControlOutput、rollDampingControlOutput、yawRateControlOutput|整包|Startup、Mixer|Mixer、Logger|全列|control_snapshots.cpp|构型、差动阻尼和偏航。未启用分支可为零，不能仅凭列存在推断控制器工作。|
|throttleControlOutput|整包|Startup、Mixer|Mixer、Logger|全列|control_snapshots.cpp|Mixer 读取控制结果时另取最新 throttleSnapshot；throttleCommand 为叠加差动前的基础值。|
|commands.local、commands.slaves[6]|分域|Startup、Mixer|Mixer、Logger|部分|mix_controls.cpp|每次先清零后混控、融合。Logger 只取 local 的两副翼、升降、油门、方向。|
|ActuatorOutput[5]|数组|Startup、Mixer|Startup、Mixer、Logger|全列|actuator_output.cpp|顺序为左副翼、右副翼、升降、油门、方向，单位 µs。包含锁定配平输出，是下发的 PWM 命令，无法证明真实舵角已到位。|
|current_time、dt|散量|Mixer|Mixer、Logger|部分|flight_clock.cpp|成功混控的微秒时间和相邻输出间隔 s。无新混控时 CSV 用 micros() 和 0。控制器另用 imu.dt。|
|timing、periodUs、previousCycles、clockStarted|分域|Mixer|Mixer、Telemetry|无|flight_clock.cpp|DWT 周期、错过发布及 IMU 到 PWM 时延。Telemetry 通过 flightTimingStats 读 timing。|

### CAN、参数和安全状态

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|rx、publishedReception|整包|Startup、Links|Links、IMUSensor、Logger、Parameters|间接|interaircraft_common.cpp|rx 是 Links 私有接收累积区，发布后 IMUSensor 取上级命令，Logger 锁存，Parameters 处理地面站查询读取接收时间。|
|publishedTransmission.local、children、generation、published、commandRevision|分域|Startup、IMUSensor、Mixer|Links、IMUSensor、Mixer|无|interaircraft_common.cpp|B/C 的 IMUSensor 发本机姿态、滤后角速度、滚转加速度和耦合项。A 的 Mixer 拷贝下行指令。不是每台都有两个业务写者。|
|controlReception|整包|Startup、Logger|Logger|部分|interaircraft_common.cpp|Logger 复制 publishedReception，取左右新鲜度并展开同伴镜像。控制主路径直接经 latest.sample.peers。|
|att_B、att_C、att_D、att_E、att_F、att_G；ang_vel_B、ang_vel_C、ang_vel_D、ang_vel_E、ang_vel_F、ang_vel_G|数组|Logger|Logger|部分|interaircraft_common.cpp|各为三元数组。无新混控时取镜像的滚转、俯仰和 p；有新混控时取 mixedInput.peers。三机只使用 B、C 槽。|
|bus（CAN Session）、filters|分域|Startup、Links|Links、Logger、HMI、Telemetry|部分|interaircraft_comm.cpp|启动配置过滤器，Links 管会话和收发。Logger 读 timestamps，HMI 看 CAN 状态，Telemetry 读计数。peerSendUs、peerReceiveUs 为兼容零列。|
|ParameterSync::local、syncKey、syncSlot|分域|Storage、Parameters|Parameters、Storage|无|parameter_sync.cpp|开机由 Storage 恢复本机勾选表，无有效文件时默认选 flight_mode。Parameters 管最多 32 项，Storage 取键列表快照。CAN 消息只传播参数值，不传播勾选状态。|
|listGeneration、savedSignature、haveList|私有|Storage|Storage|无|parameter_sd.cpp|本机清单交替保存到 psync0.bin 和 psync1.bin。仅保存键、代次及校验等信息，实际值随 SD 参数保存。禁用保存时只在 RAM 更新。|
|ParameterSync::bus.rx、head、used|队列|Links、Parameters|Links、Parameters|无|parameter_sync.cpp|Links 从 CAN 收到键值后入 32 槽环形队列，Parameters 取出校验后走 saveOne。收到值不自动勾选。|
|ParameterSync::bus.tx、pending|整包|Parameters、Links|Links、Parameters|无|parameter_sync.cpp|Parameters 填 8 B 的 key、bits，Links 提交后清 pending。首次勾选强制发送一次。|
|pendingPitchController|散量|Links、Parameters|Links、Parameters|无|parameter_service.cpp|Links 提议保存 A 的俯仰选择，Parameters 处理并清请求。|
|pitchConfigured|散量|Storage、Parameters|Parameters|无|parameter_service.cpp|开机根据本机勾选恢复，显式配置后阻止后台覆盖。实际控制仍取本拍命令。|
|flightParameterTable()::parameters、table、count、indices、defaults|整包|Storage|Storage、Parameters|无|parameter_registry.cpp|启动建表并缓存索引、默认值，描述符通过指针绑定各模块内存。可变同步元数据另列。|
|candidate、transfer、loadState、loadStats、eepromLoaded、storageReady|私有|Storage、Parameters|Storage、Parameters|无|parameter_service.cpp|启动恢复、运行期校验与候选值缓冲。提交由 applyCandidateParameters 等入口执行。|
|ControlParameters 命名空间及注册参数|散量|Storage、Parameters|Storage、Parameters、FlightMgr、IMUSensor、ImuBasedControl、AirspeedBasedControl、AirspeedSensor、Radio、Mixer、Logger、Links、Telemetry、HMI、Startup|部分|parameter_registry.cpp|交互索引逐项列出参数名、真实存储位置、读取者及介质。实飞 CSV 直接取两个构型参数。|
|tuningPending、RadioTuning::processed、channels|分域|FlightMgr、Parameters、Storage|FlightMgr、Parameters|无|radio_tuning.cpp|FlightMgr 检测输入变更并置请求；Parameters 将可调值一起提交，更新 processed 并再次唤醒 FlightMgr。|
|RadioTuning::published|整包|Startup、Parameters|Parameters、Telemetry、FlightMgr|无|radio_tuning.cpp|调参状态副本，由 GCS 回复和 X6 数据流读取。|
|flightLocked|散量|HMI、Parameters|HMI、Parameters、Mixer、Storage、Logger、Telemetry、IMUSensor、AirspeedSensor、Rotate|间接|flight_lock.cpp|静态初值 true。HMI 申请切换，参数或重启可强锁。isFlightLocked 还合并两个重启标志。与 controlEnabled 分开判断。|
|rebootRequired、maintenanceBusy|散量|Storage、Parameters|Parameters、HMI、IMUSensor、Mixer、AirspeedBasedControl、FlightMgr、Links、Logger、Storage、Telemetry、AirspeedSensor、Rotate|无|parameter_service.cpp|前者阻止继续控制并参与锁定；后者防止维护中解锁。读者为这组标志的并集。|
|pending、replyQueued、waiting、replyTime（重启）|分域|Parameters、Telemetry|Parameters、HMI、IMUSensor、Mixer、AirspeedBasedControl、FlightMgr、Links、Logger、Storage、Telemetry、Rotate、AirspeedSensor|无|device_reboot.cpp|Parameters 发起并确认回包入队，Telemetry 等待发送再复位。其他任务经 deviceRebootPending 或锁定条件读 pending。|
|job、phase、safeOutputApplied、startedAt|分域|HMI、Parameters、Mixer、IMUSensor、Rotate、AirspeedSensor|HMI、Parameters、Mixer、IMUSensor、Rotate、AirspeedSensor|无|sensor_calibration.cpp|面板或地面站发起，Mixer 确认安全输出，传感器任务采样，参数任务处理需要持久化的结果。|
|sums、samples、pressureSquares、result、calibrationWrite|分域|HMI、Parameters、IMUSensor、Rotate、AirspeedSensor|IMUSensor、AirspeedSensor、Rotate、Parameters、HMI|无|sensor_calibration.cpp|按校准阶段交接，IMU 偏置和角度零位经 Parameters 保存；差压零偏在 AirspeedSensor 直接生效。|

### 服务、存储和调度资源

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|latestSample（FlightServiceSample）|整包|Logger|Logger、Telemetry、Parameters|部分|flight_service_sample.cpp|Logger 在临界区构建服务快照，其他任务调用 copyFlightServiceSample。Storage 读队列副本。|
|latestSample.sampledMs、locked、radioValid、leftFresh、rightFresh、airspeedStatus、radioRaw、targets.segmentedRoll|分域|Logger|Telemetry、Parameters、Storage|快照|flight_service_sample.h|这些字段进入样本或队列副本；各服务选择性使用。Storage 接收完整队列项，CSV 序列化跳过这些字段。|
|sampleFlightServices 内 lastRevision|私有|Logger|Logger|无|flight_service_sample.cpp|和 mixedInput.revision 比较，决定采用混控配对分支还是当前测量分支。|
|logQueue、logQueueState、logBuffer|队列|Startup、Logger、Storage|Logger、Storage|部分|freertos.cpp|16 份 FlightServiceSample 按值排队，50 Hz 下相当于 320 ms 待写量。满时新样本入队失败。|
|drops|散量|Logger|Telemetry|无|logger_task.cpp|原子丢样计数。只统计尝试入队且失败的样本，不含文件暂停和写失败。|
|filename_sd、dataFile、fileCycle、dataString、headerWritten|私有|Storage|Storage|无|flight_log.cpp|文件对象、行缓冲和刷盘进度。文件编号也用于生成文件名。|
|status、logFileOpen、writeFailures、fileNumber、cardMiB、sdReady|分域|Storage|Storage、Logger、Telemetry、HMI|无|flight_log.cpp|文件是否接收样本、错误和状态查询。Logger 创建文件的调用在 Storage 中执行。|
|requestQueue、requestQueueState、requestBuffer、storageOwner、storageWakeSignal、wakeState|队列|Startup、Storage、Parameters、Telemetry、Logger、HMI|Storage、Startup、Parameters、Telemetry、Logger、HMI|无|freertos.cpp|显式请求队列深度 1，传 StorageRequest 指针，调用者等完成。Logger 只发唤醒，HMI 解锁可唤醒。|
|ParameterStore::sd、ee|分域|Storage、Parameters|Storage、Parameters、HMI|无|parameter_storage.cpp|两个介质独立维护变更版本、保存版本、期限与结果。校准查询可检查写入版本。|
|ParameterStore::snapshot、configured、table、count|整包|Storage|Storage|无|parameter_storage.cpp|短临界区内复制注册值，退出后写介质。configured 供仿真值源使用。|
|ParameterSD 内 activePath、validValue、storageReady、aircraftIdIndex、count、table、defaults、fileData、fileSeen、previous、verified|私有|Storage|Storage|无|parameter_sd.cpp|SD 参数读写、备份和校验缓冲，saveEnabled 另见参数表。|
|EEPROM 内 aircraftIdIndex、next、count、state、table、active、current|私有|Storage|Storage|无|parameter_eeprom.cpp|EEPROM 参数块、版本、恢复状态和验证缓冲。|
|active（SD 文件会话）|散量|Storage|Storage、Parameters、Logger、HMI|无|sd_file_service.cpp|USB 文件操作时暂停普通日志入队，文件会话结束后恢复。|
|lastCommand、lastActivity、lastResponse、block、offset、source、fileCrc、fileSize、directory、reply、lastEpoch|私有|Storage|Storage|无|sd_file_service.cpp|文件读取会话和分块缓存，reply、lastEpoch 在 storage_files.cpp。|
|usbParameters、x6Parameters|分域|Telemetry、Parameters|Telemetry、Parameters|无|telemetry.cpp|ParameterChannel 的命令由 Telemetry 投递，Parameters 消费并发布回包，Telemetry 发送后释放。epoch 区分连接。|
|usbFiles|分域|Telemetry、Storage|Telemetry、Storage|无|telemetry.cpp|文件请求和应答走独立通道，交 Storage 处理。|
|usbSession、radioSession|私有|Parameters|Parameters、Telemetry|无|parameter_service.cpp|Parameters 解析 USB/X6 命令，执行 handleGroundStationCommand；回包内容交 Telemetry 发送。|
|diagnosticQueue、diagnosticRead、diagnosticCount|队列|Telemetry、Parameters、Links、HMI、IMUSensor、Rotate、AirspeedSensor|Telemetry|无|parameter_service.cpp|按整段文本排队，链路诊断、校准提示和调试输出共用。|
|usbLink、x6Link、tuning、observedUsb、transmitBuffer、usbOnline|分域|Startup、Telemetry|Telemetry、HMI|无|telemetry.cpp|收发游标、X6 周期和连接状态。HMI 通过 lastGroundContact 读取连接概况。|
|printControlMode 和 printActuatorOutput 内 frame|私有|Telemetry|Telemetry|无|debug_print.cpp|调试格式化或节拍状态，相关开关见参数表。|
|displayReady、synchronized、addressNeeded、last、page、dirty、led2On、display、retryAt|私有|Startup、HMI|Startup、HMI|无|human_interface.cpp|显示设备、页面差分、重试和指示灯。|
|Oled::menu、pollKeys 内 raw、edge、used、stable、blocked、pressed|私有|HMI|HMI|无|status_menu.cpp|按键消抖、长按和操作确认，真实锁定和校准状态另列。|
|stats.gyroMs、accelMs、gyroSamples、accelSamples、fifoResets、imuMissed、sampleUs、publishUs、publications|分域|IMUSensor|HMI、Parameters、Telemetry|无|freertos.cpp|同一个 ImuPipelineStats 对象的惯导字段。读取任务通过 imuPipelineStats 拿副本。|
|stats.airspeedReads|分域|AirspeedSensor|HMI、Parameters、Telemetry|无|air_sensor_task.cpp|采集计数，不等于空速 PI 运行次数。|
|stats.airspeedUpdates|分域|AirspeedBasedControl|HMI、Parameters、Telemetry|无|freertos.cpp|成功发布油门的次数。|
|stats.manualUpdates、stats.stabilizeUpdates|分域|ImuBasedControl|HMI、Parameters、Telemetry|无|freertos.cpp|按工作类别统计成功发布次数。HMI 或 GCS 只显示统计副本中的部分字段。|
|wire1Mutex、wire1MutexStorage|资源|Startup、HMI、Rotate|HMI、Rotate|无|freertos.cpp|Wire1Lock 串行访问共用总线。互斥量保护总线，不决定角度与空速是否同拍。|
|各任务的 …Handle、…Tcb、…Stack|资源|Startup、内核|内核、Telemetry|无|freertos.cpp|按线程表逐项分配。业务任务通过 notify… 接口使用对应目标句柄，Telemetry 查询栈余量。|

### 非周期任务来源和硬件边界

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|固件宏、constexpr、默认初值|常量|编译与静态初始化|Startup、Storage、IMUSensor、ImuBasedControl、AirspeedBasedControl、Mixer、Links、Radio、FlightMgr、Parameters、Telemetry、HMI、AirspeedSensor、Rotate、GPS、Logger|无|flight_config.h|机数、传感器选择、控制常数、GPIO 与周期等。IBS 的 k1、k2 等函数内常量不是可写全局量。|
|ibsAllocationSettings|常量|编译与静态初始化|ImuBasedControl、Mixer|无|ibs_master_mixer.h|实板为 constexpr，suppressLocalDamping 决定三机 IBS 阻尼策略。只有 SIL 单独保留试验覆盖变量。|
|COFLY_GIT_COMMIT|常量|构建脚本|Parameters、HIL|无|ground_station_service.h|构建时生成，CAPS 回复的 git_commit 用于标识固件来源。|
|base_B_madgwick、Imu::bmiSettings、Gps::probeBauds、X6::command 内 names|静态初值|编译与静态初始化|Startup、IMUSensor、GPS、Parameters|无|filters.cpp|初值或查表对象，分别见 filters.cpp、bmi088_fifo.cpp、gps.h 和 x6_parameters.h。|
|activeId|散量|Storage|Startup、IMUSensor、ImuBasedControl、Mixer、Links、FlightMgr、Parameters、Telemetry、HMI、AirspeedBasedControl|无|aircraft_config.cpp|源为 EEPROM 的 aircraftIdParameter，启动时锁存。各模块经 aircraftId 或 aircraftConfigurationValid 取身份。|
|systick_cycle_count、systick_millis_count、ARM_DWT_CYCCNT|计数器|Tick 中断、硬件|IMUSensor、ImuBasedControl、Mixer、Links、Radio、AirspeedSensor、Rotate、GPS、Logger、Parameters、Storage、HMI、Telemetry、Startup|间接|teensy_4.cpp|系统时间源。TickHook 每毫秒更新 Arduino 计时，DWT 硬件计数。CSV 时间另由 Mixer 或 Logger 取样。|
|UartRx::storage、receivers、usbWake|分域|Startup、DMA、UART 中断、USB 中断、Radio、GPS、Telemetry|UART 中断、Radio、GPS、Telemetry|无|uart_rx.cpp|DMA 写各端口环形区。中断登记进度或异常，所属任务 drain 对应端口。usbWake 在 USB 到 UART 唤醒之间传递。|
|UartRx::staging、gpsTx、x6Us、x6Size、x6Offset|分域|Startup、Radio、GPS、Telemetry|Radio、GPS、Telemetry|无|uart_rx.cpp|各端口搬运缓冲。gpsTx 是 GPS 发送缓冲，x6 前缀状态归 Telemetry。|
|FrameRx::usbPackets、usbHead、usbSerial、usbEpoch、usbDrops|队列|USB 中断|Telemetry|无|frame_rx.cpp|USB IRQ 接收包与连接世代，Telemetry 消费；其余服务通过会话或通道标识判断旧请求。|
|FrameRx::usbTail、usbConsumed、offset、lineStorage、text|私有|Telemetry|Telemetry|无|frame_rx.cpp|USB 和 X6 分帧、文本行队列以及消费进度。|
|FrameRx::sbus|私有|Radio|Radio、Telemetry|无|frame_rx.cpp|Radio 从 DMA 抽取 SBUS。计数经接口提供诊断。与 radio_comm.cpp 的 sbus 对象分开。|
|FrameRx::enabled、controlDepth、deferred|分域|Startup、ImuBasedControl、AirspeedBasedControl、Mixer、UART 中断、CAN 中断|ImuBasedControl、AirspeedBasedControl、Mixer、UART 中断、CAN 中断、USB 中断|无|frame_rx.cpp|控制窗口只延后部分接收唤醒，外设继续收数据。USB 另经 UART 转交通知。|
|CanFdDriver::controller、_CAN3、syncMaster、FlexCAN3 邮箱|资源|Startup、硬件、Links|CAN 中断、Links|间接|can_fd_driver.cpp|硬件收帧、Links 解析和提交。CAN 中断只做唤醒与对时捕获。|
|CanFdDriver::anchor|分域|CAN 中断、Links|Links|间接|can_fd_driver.cpp|IRQ 捕获 TIMER 和 micros 配对，Links 结合邮箱时间戳生成 canSync.id 与 localUs。|
|g_yield_task、g_event_responder_task、定时器和空闲任务资源|资源|系统移植层、内核|内核、EVENT、Tmr Svc、YIELD、IDLE|无|teensy_4.cpp|由内核或移植层创建，区别于 freertos.cpp 的应用任务句柄。|

**哪些属于“非线程产生”**　调度前就有的常量和静态初值、硬件计数器、DMA 字节和中断捕获值属于这一类。传感器、SBUS、CAN、USB、SD 和 EEPROM 是外部数据来源，但例如 `Gps::published`、`att`、`flight_mode` 仍由 CPU 任务解码或装载后写入。`Startup` 本身也是任务。`stats`、`latest` 和 `published` 都有多个写者，只能按成员判断归属。

**哪些不是全局变量**　`imuSensorTask` 的 `batch`、`linkTask` 的 `peers`、`airspeedSensorTask` 的 `sensor`、`airspeedBasedControlTask` 的 `sample`、`mixerTask` 的 `lastRevision` 和 `telemetryTask` 的 `debugDue` 都在任务栈上。任务不退出时它们会长期存在。`ControlSnapshots::Inputs in`、`Outputs out` 是每次调用的局部副本。`SharedStateGuard` 是临界区工具，使用它不代表所有相关变量构成一个统一事务。

## 一行实飞日志究竟记录了什么

`Logger` 在 `sampleFlightServices` 里先锁存辅助传感器，再锁存 CAN 输入并生成 `latestSample`。`Storage` 以队列副本生成 `datalogNNN.csv`，数组从 0 编号。列序号从 1 开始，完整列名和来源可在[交互索引](thread-dataflow.html#log)逐列查询。

|列序号|字段组|取数说明|
|---|---|---|
|1～2|current_time、dt|有新混控时用输出时钟，否则取当前 micros() 并置 dt=0。|
|3～25|惯导、空速、角度和有效位|四元数至线加速度用配对分支。辅助量另取 Logger 当时的锁存值。|
|26～33|八路归一化遥控|取采样时的通道值，和本拍 manual_input 可能相差一帧。|
|34～38|ActuatorOutput[0…4]|下发给执行器的命令，包含锁定配平。|
|39～47|模式、控制选择、构型和制动|configurationAngle 从参数的度换成 rad。|
|48～61|manual_input、targets|直通量、四项基本目标、六项构型目标。|
|62～153|等效与分段滚转、俯仰 PID/INDI、阻尼、偏航、油门、构型|取上次被 Mixer 接受并发布的结构，不采未混控的 completed。|
|154～158|commands.local|本机 PWM 映射前的五个逻辑量。|
|159～176|wingAttitude、wingRollRate|每槽两角和一个 p。数组保留 B～G 宽度。|
|177～184|左右链路时间|本地发送和接收时间有效，远端旧时间字段保留零。|
|185～206|rollIbsControlOutput|两段参考、测量、角加速度增量及三机命令和估计舵角。|
|207～208|linkTimes.canSync|同步序号与本地对时参考。|
|209～239|gps|在线和有效标记、接收时间、UTC、定位、速度、精度和滤波量。关闭 GPS 后没有这 31 列。|

有新混控时使用 `mixedInput.imu` 和 `mixedInput.peers`，否则使用最新惯导数组和同伴镜像，保留原控制结果。`dt` 是输出间隔，**不是相邻 CSV 行的采样间隔**。同一 GPS 解算可被读到多次，应结合 `gps.receivedMs` 和 `gps.raw.towMs` 判断新样本。

### 哪些数据不能从 CSV 直接还原

- `sampledMs`、`locked`、`radioValid`、`leftFresh`、`rightFresh`、`airspeedStatus`、`radioRaw[8]` 和 `targets.segmentedRoll[6]` 会进服务样本，没有各自对应的飞行列。`segmentedRollControlOutput.angleTarget` 是执行分支的目标，和原始意图分开。
- 同伴 yaw、q、r、IBS 单机上行的 acceleration、coupling、receivedUs、各从机下行完整贡献、分配前后的中间量及控制器历史没有完整保留。IBS 的两段 acceleration 与三架飞机各自的角加速度含义不同。
- `sequence`、`revision`、各 epoch、原始 FIFO 批次、任务统计、队列丢样计数、锁定原因、每拍的参数版本都没有独立列。仅凭 CSV 无法逐拍重建任务调度或证明某次参数修改的生效时刻。
- 只有日志文件可接收、无 SD 文件会话且未等待重启时才尝试入队。暂停写卡时服务样本仍可刷新。队列满和 SD 写失败分别看 `droppedFlightLogSamples()` 与 `flightLogWriteFailures()`。
- 参数持久化按 [注册表](../src/parameters/parameter_registry.cpp) 区分 168 项 SD 和 12 项 EEPROM。它们属于配置快照，SD 保存还受开关和合并期限影响。`COFLY_RTOS_TRACE=0`，当前不会另存调度追踪。

## HIL 与 SIL 的差异

`teensy41_hil` 启动后有 10 个常驻应用任务。Storage、HMI、Radio、FlightMgr、Links、IMUSensor、ImuBasedControl、AirspeedBasedControl、Mixer 和 HIL。HMI 的栈深改为 512 字，只显示模式。Radio、FlightMgr 全部创建，仅在适用步骤派发。GPS、AirspeedSensor、Rotate、Logger、Parameters、Telemetry 没有各自的实飞线程。HIL 会话经 `done` 事件组推进工作。SIL 将派发改为同步函数调用，不能用它推断实板线程抢占次序。

|对象或成员|形态|写入|读取|CSV|代码|含义与边界|
|---|---|---|---|---|---|---|
|sessionStorage、session、backend、booted、usbLine、usbLength、usbOverflow、wasLink、shownRunning、shownReboot、lastReboot|私有|HIL|HIL|无|hil_entry.cpp|HIL 会话状态、串口输入与显示节拍。|
|Hil::pending、indexInSession、ready、air、airFilter、airSchedule、virtualPwm|分域|HIL、IMUSensor、Mixer|HIL、IMUSensor、Radio、Mixer|间接|hil_runtime.cpp|会话填 pending，IMUSensor 注入传感器及准备空速，Mixer 生成虚拟 PWM。|
|Hil::simulated、mixedInput、permit、done、doneStorage|分域|Startup、HIL、IMUSensor、Radio、FlightMgr、Links、Mixer、ImuBasedControl、AirspeedBasedControl|HIL、IMUSensor、Radio、FlightMgr、Links、ImuBasedControl、AirspeedBasedControl、Mixer|间接|hil_output.cpp|仿真时钟在 hil_clock.cpp，混控副本独立于实飞文件，done 和 doneStorage 在 freertos.cpp 用于任务完成屏障。|
|rx、tx、quietSince、fault、quiet、ready、rxJob、sending、quietSeen、receiving|私有|HIL、Links|HIL、Links|无|hil_can_phase.cpp|仿真 CAN 交换阶段和收发进度。|
|nodeId、status、lastInit、hilSocket()::udp、explicitIdentity、report|私有|HIL、Storage|HIL、Storage|无|hil_network.cpp|网络节点和套接字；身份与装载报告在 hil_profile.cpp。|
|Hil::file、total、before、values、applied、present、ramOnly、received、originalSave|私有|HIL|HIL|无|hil_virtual_params.cpp|虚拟参数及会话还原，和实飞板卡参数持久化分开。|
|latestSample、withFlightLog 内 row、rows、lengths、head、tail、queued、logFile、sdReady、recorded、errors、dropped|分域|HIL、Storage|HIL、Storage|部分|hil_observation.cpp|会话按提交步取样。二进制飞行载荷使用公共 206 字段。板载 HIL 文件含公共 206 列、CAN 对时 2 列和仿真 13 列，共 221 列。|
|groundPending、reply、command、txLength、txOffset、lastStep、hasCommit、lastFlush、maxSdUs、slowSince、usbDropped、usbStalls、nextStreamFrame 静态计数|私有|HIL、Storage|HIL、Storage|无|hil_observation.cpp|仿真遥测、USB 回包和写卡统计。|

## 维护和校核范围

本清单覆盖 `src` 的实飞应用全局量、主要文件私有状态和函数静态状态，按同用途成组列出。分组行的读写者为所列成员的并集，细分方向见说明。内核、第三方库及硬件寄存器只列与应用的交界。交互版的参数与 CSV 索引从源码展开，任务与变量关系由人工沿调用链核对，属于静态分析，没有进行实板时序测量。

在仓库根目录运行 `python tools/documentation/thread_dataflow.py` 可重新生成页面，附加 `--check` 可检查页面是否与文档和源码一致。修改任务创建、数据传递、参数或日志字段时请同时复核本表中的写者、读者和取样说明。

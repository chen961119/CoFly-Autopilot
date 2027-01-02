# 参数模块

本目录处理内存参数、校验和编解码。[Storage](../storage/) 负责实际读写介质。`platformio.ini` 为普通和调试环境统一配置 `src` 为头文件搜索根目录，引用使用 `parameters/parameter_service.h` 等完整模块路径。

| 文件 | 职责 |
| --- | --- |
| `control_parameters.h/.cpp` | 控制参数的 RAM 变量与默认值，控制算法直接读取 |
| `parameter_registry.h/.cpp` | 参数类型、范围、名称、变量绑定、存储介质、生效方式及访问权限 |
| `radio_tuning.h/.cpp` | CH5～8 的参数映射校验、解析、调节和当前值回传 |
| `parameter_indices.h` | 初始化时按名称缓存飞机身份、PWM、IMU 和遥控校准的表下标 |
| `parameter_storage_config.h` | 名称、记录缓冲、参数数量上限及 EEPROM 槽地址/大小 |
| `parameter_record.h/.cpp` | 单条 `name:type=value` 编解码和精确 float32 文本转换 |
| `parameter_text.h/.cpp` | SD/EEPROM 共用的 `COFLY_PARAMS` 文本容器（含飞机总数、编号）、记录计数和 CRC32 校验 |
| `../storage/parameter_sd.h/.cpp` | SD 主文件与备份的读取、保存、读回校验及恢复 |
| `../storage/parameter_eeprom.h/.cpp` | EEPROM 主槽与备份槽的读取、保存、校验及恢复 |
| `../storage/parameter_save_debounce.h` | 每种介质独立的 2 秒延迟保存与失败重试计时 |
| `imu_calibration_integrity.h` | 完整 IMU 校准组的指纹校验 |
| `actuator_parameter_validation.h` | 五路 PWM 上下限的整份候选快照校验 |
| `parameter_service.h/.cpp` | 初始化、参数校验、RAM 更新、校准组提交和 USB/X6 参数协议 |
| `../storage/parameter_storage.h/.cpp` | Storage 任务对各介质独立调度保存、校验写入结果和处理失败重试 |

添加或调整参数时，优先修改 `parameter_registry.cpp`。修改每行的 `storage` 可选择 SD 或 EEPROM；IMU 校准组必须整体使用同一介质。控制参数默认值在 `control_parameters.cpp`，飞机身份和传感器变量仍由对应硬件模块持有。

刹车副翼偏置 `brake_aileron_offset` 为 Control 组 float32 SD 参数，默认 0.1、范围 0～1，立即生效并沿用 SD 延迟保存。仅主机读取该参数，刹车启用时向本机及从机两路副翼分别叠加同一归一化下偏偏置；设为 0 时不叠加。实际 PWM 变化随各机行程标定而变，最终 PWM 上下限保持独立。旧 SD 文件缺少该项时使用默认 0.1，后续保存补齐该项。

升降舵到副翼交联 `elevator_aileron_gain` 为 Control 组 float32 SD 参数，默认 -0.05、范围 -1～1，下一控制周期生效并沿用 SD 延迟保存。交联量为 `gain * elevator`，同量叠加到本机两路副翼；0 关闭、负值反向、正值同向，副翼和升降舵均以下偏为正。主从机各自读取本机参数，默认等效于原来的 `-elevator/20`。从机手动模式使用上级升降舵指令做交联，增稳使用本机 PID/INDI 的舵面贡献，不把上级前馈重复计入交联。滚转阻尼、升降舵输出及通信融合不变。旧 SD 文件缺项时使用默认 -0.05，后续保存补齐。

多机主机的 SD 参数 `roll_controller` 默认 0 使用等效 PID，1 使用[分段 PID](../../docs/segmented-roll.md)。两个 PID 共用滚转增益、前馈、积分限幅和滤波参数。仅三机支持 2，即[分段增量式反步法](../../docs/roll-ibs.md)，使用独立指令模型和控制增益，要求两侧从机都提供新版角加速度反馈。

以下两个无量纲参数随本机 SD 参数保存，修改后立即生效。取值范围 0～1 表示允许输入的范围，实飞稳定范围尚未验证。0 只将当拍新增修正量置零，舵机估计历史仍然保留。

| 参数 | 默认值 | 生效范围 |
| --- | ---: | --- |
| `ibs_roll_increment_gain` | 0.2 | 三机主机的 IBS 滚转，BA、AC 两段角加速度增量共用 |
| `indi_pitch_increment_gain` | 0.7 | 各机本地的 INDI 俯仰，缩放升降舵增量 |

三机可在地面站逐项勾选需要同步的俯仰增量系数。两种 PID 的计算均不使用这两个值。SIL/HIL 虚拟文件须包含这两行并更新 COUNT 和 CRC32。

执行 IBS 分配时仅使用本机的 `ibs_roll_eff`，三个位置共用该系数。旧表按本机编号读取对应项。段长 `ibs_roll_segment_length_m` 为 BA 和 AC 共用的机身中心距，默认 1.5 m，输入范围 0.1～10 m。各机的 PWM 端点由各机独立保存。见[三机滚转分配](../../docs/roll-ibs.md#从角加速度增量到副翼)。旧 SIL 参数文件可整组缺少 IBS 标定，部分缺项时导入失败。

地面站“PID控制”提供 `roll_pid_rate_limit_dps`、`pitch_pid_rate_limit_dps`，均默认 240°/s。等效、分段滚转 PID 共用前者。俯仰 PID 单独使用后者。在线缩小限幅时，外环更新也限制 B_loop 的历史输出。

地面站“增量式控制”提供 [INDI 外环增益、前馈限幅及目标 q 限幅](../../docs/indi-variable-naming.md)和 [IBS 两个增益及两级指令模型参数](../../docs/roll-ibs.md#控制与指令模型)。这些参数和两个 PID 限幅均支持在线修改、勾选同步和 SD 保存，旧表缺项采用原代码常量。

俯仰 INDI 的舵机估计模型使用 `indi_pitch_servo_delay_ms`（纯延迟，默认 10 ms）和 `indi_pitch_servo_tau_ms`（一阶时间常数，默认 15 ms）。`indi_pitch_effectiveness` 是参考空速下的升降舵舵效，默认 −275 (rad/s²)/rad。

`indi_pitch_eff_ref_mps` 设置本机的舵效参考空速，默认 15 m/s，范围 10～20 m/s，修改后立即生效。各机独立保存。实测空速按本机 `airspeed_min` 和 `airspeed_max` 限幅，默认 10～20 m/s。计算式为 `G = G_ref × (限幅空速 / 参考空速)²`。空速无效时使用 G_ref。旧文件缺少这一项时采用 15 m/s。

SD、SIL/HIL 和地面站导入旧文件时，会把 `indi_pitch_servo_delay_s` 和 `indi_pitch_servo_tau_s` 乘以 1000 转为毫秒。保存及在线设置使用新名称。已保存的参数优先于默认值，例如旧卡里的延迟 0.03 s 会保留为 30 ms，舵效 −113.65 也会保留。

Configuration 组中以下两个 float32 SD 参数由主机使用，在线修改在下一控制周期生效，旧卡缺项使用默认值。

- `configurationAngle` 为对称滚转偏置，默认 0°，输入范围 −30°～+30°。正值表示上反。分段模式下左段加、右段减，所有同侧段偏置相同。CH7 不再改变目标。SD 及地面站按度输入，内部目标、CSV 日志和模式诊断使用弧度。
- `configurationControlScale` 仅缩放等效滚转 PID 内部的构型输出，默认 0，范围 0～2。设为 0 时保留测量并清除构型积分、速率目标和输出，1 为原倍率。分段 PID 和 IBS 使用 `configurationAngle` 生成[两段目标](../../docs/segmented-roll.md#对称上反与下反)，构型倍率不参与这两种控制及其混控。

控制器内部统一使用弧度，30、0.01 和执行器尺度补偿直接合入现有参数值，不再新增输出字段或输出增益参数。滚转/构型的 P/I/D/FF（有对应项时）变为旧值的 `0.02 / Units::toRadians(1.0f)`，俯仰变为旧值的 `0.05 / Units::toRadians(1.0f)`；角度外环 Kp/Ki 和 Kp_Flap 变为旧值的 30 倍。角度常量用 `Units::toRadians(原度数)` 定义；五项乘 Ki 前的误差积分限幅从 45 改为 `Units::toRadians(45.0f)`：角度积分为 rad*s，角速度积分为 rad。k_Clp 变为旧值的 `0.00625 / Units::toRadians(1.0f)`。偏航控制和空速控制参数不作此次换算。主从 mixer 直接使用最终舵面尺度，不再末尾乘 2/5；PID 等效性以提交 528c840 为基准；按明确选择，INDI 模式采用与 PID 相同的副翼主分配尺度，其滚转/构型贡献为该提交 INDI 分配的 2 倍，详见 [核对说明](../../docs/control-output-equivalence.md)。

名称是参数唯一标识，注册表不再维护数字编号。内部成组校验和校准在初始化时按名称解析并缓存下标，后续直接访问；单项保存接口为 `saveParameterValue(name, value)`。注册表行可自由重排，不改变校验或存储语义。地面站默认沿用固件返回的注册表顺序；RC 和 PWM 各通道按 min、trim、max 相邻排列，再列方向、模式等项，参数名称和值不变。遥控校准协议仍按 MIN/MAX/TRIM/REV 传值，与界面排列无关。

EEPROM 参数 `sd_param_save_enabled` 默认 1。设为 0 时照常加载 SD 参数，但禁止所有参数快照写入，包括启动迁移、延迟保存、重启刷新和整组保存。普通参数和遥控映射可在内存修改；需要确认写卡的恢复默认与遥控校准会拒绝。重新启用后，仍在内存中的待保存变动重新计时，关闭期间重启则丢弃这些变动。EEPROM 和飞行日志独立。

默认启用保存时，EEPROM 参数仅在锁定时可修改；普通 SD 参数在锁定或解锁时均可修改。参数修改先更新 RAM；实际发生变化时，将对应介质标为 dirty，并重置该介质的 2 秒计时。同值写入不重置计时。EEPROM 与 SD 均在到期后保存当前完整快照；SD 在解锁时也会保存，强制刷新同样可写入。失败保留 dirty 并在 2 秒后重试，SD 重试不受锁定状态限制。重启命令要求锁定并强制保存待写数据。重启生效参数一旦变化，重启提示与禁止解锁状态保持至设备重启。专用 IMU/遥控校准流程仍要求锁定。

新文件第一行以空格分隔 `COFLY_PARAMS`、`AIRCRAFT_COUNT` 与 `AIRCRAFT_ID`，第二行记录参数条数，CRC 覆盖整个头部；兼容加载原 V8 及飞机信息分三行的文本并迁移保存。USB `BEGIN` 的文件标识同步更新，其他参数记录和读写命令不变。PC 地面站的匹配实现位于 `tools/ground_station/parameter_file.py`。存储格式、容量和迁移行为详见 [参数存储说明](../../docs/parameter-storage.md)。

固件使用 `pio run -e teensy41 -e teensy41_debug` 构建。参数服务与 EEPROM 主备故障测试已完成验证；按项目要求，测试脚本在验证后删除。

八路遥控归一化参数为 `RC1_MIN/MAX/TRIM/REV/DZ` 至 `RC8_MIN/MAX/TRIM/REV/DZ`，直接绑定 `radio_comm` 的参数，全部位于 SD，可通过普通参数读写接口修改。

五路执行器软件限幅为整数 SD 参数 `pwm_servo1_min_us/max_us` 至 `pwm_servo5_min_us/max_us`。五路均默认为 1000～2000 μs，配平默认 1500 μs。`pwm_channel1_mode` 至 `pwm_channel5_mode` 默认均为 0：模式 0 接收 -1～1，按 min/绝对 trim/max 三点插值；模式 1 接收 0～1，按 min/max 两点插值。五路统一调用 `actuatorCommandToPwm`，调用方负责匹配范围；当前舵面应使用 mode=0，油门必须设置并保存 mode=1，不再有油门专用转换函数。模式 0 要求 min<=trim<=max，模式 1 的 trim 仅为安全位置、可在解锁范围外（仍需在驱动范围内）。锁定或解锁时均可修改并立即生效，最后变动满 2 秒后保存；行程每周期使用当前参数，不缓存。各路锁定输出均直接使用本机绝对 trim。普通单向电调可设置油门 mode=1、trim=1000。旧 SD 文件缺少模式时补默认 0，因此油门模式须核对；已存上下限倒置或模式 0 中位越界时，按统一默认值修复问题通道的行程或中位，并迁移保存。旧相对偏置 trim 须按 1500+旧值手动转换后保存，不自动迁移。

整数 SD 参数 `pitch_controller` 选择增稳俯仰算法，0 为默认 PID，1 为 INDI。单机使用本机设置。多机实际执行 A 通过 [CAN FD 指令](../links/README.md)下发的选择。实机三机恢复了该项勾选、手动配置该项或收到该项参数写入后，本次上电期间不再用每帧飞行指令覆盖本机配置。实时控制仍跟随 A。

尚未显式配置时，从机的 Links 任务只提交最新选择。Parameters 在值变化时调用 `saveParameterValue("pitch_controller", value)`，锁定和解锁时均可修改。SD 卡可写且 `sd_param_save_enabled=1` 时，Storage 在最后一次 SD 参数变化约 2 秒后自动保存。相同指令不重启计时。

`V_cruise` 为 float32 SD 参数，默认 13 m/s，允许范围 0.1～100 m/s。偏航协调转弯计算直接读取该参数，修改后下一控制周期生效；通过现有参数保存/加载流程持久化，旧文件缺少该项时保留默认值。

增稳空速 PI 使用 `airspeed_control_enabled`、`airspeed_min/max`、`throttle_cruise`、`Kp_airspeed`、`Ki_airspeed` 和 `airspeed_lpf_hz` SD 参数；源码默认关闭（0），设为 1 后启用。IBS 和俯仰 INDI 也用 `airspeed_min/max` 限幅，直通油门时仍然生效。旧 SD 卡会保留原值，例如 8～22 m/s。三机分别读本机参数。范围、回退和调参说明见 [简单空速控制](../../docs/airspeed-control.md)。

执行器调试：整数 SD 参数 `usb_actuator_output_debug` 默认 0，设为 1 后立即启用 `printActuatorOutput(int enabled)`，打印本机 `ActuatorOutput[5]`。字段顺序为 ail1、ail2、ele、thro、rudd，单位 us；打印点位于最终限幅、锁定覆盖和舵机写出之后，配置无效时打印本机安全位置。仅通过 USB 发送，忙时跳过，不等待发送空间。参数通过既有延迟保存机制持久化。

空速调试：整数 SD 参数 `usb_airspeed_debug` 默认 0，仅接受 0/1。设为 1 后立即启用 `printAirspeed(int enabled)`，在空速采样之后打印 `[AIRSPEED] airspeed=... (m/s)`；锁定或飞机身份未配置时也可查看。仅通过 USB 发送，忙时跳过，不等待发送空间，不额外读取传感器。参数通过现有延迟保存机制持久化，旧参数文件缺少该项时默认关闭。

空速诊断的 `airspeed` 为未滤波换算值，`filtered` 为控制器反馈值，单位 m/s。`rx` 表示最后一次总线事务的可读字节数，`read_ok` 表示本次取得通过复读检查的新压力。成功时 `status` 为首帧状态，失败时为被拒绝帧的状态，短读为 255。`raw`（14 位压力计数）、`pressure/zero/dp`（压力、零点、带符号差压，Pa）和 `temp`（℃）保留上次通过检查的数据。

- `reads` 统计接纳的样本，`failed` 统计短读，`stale` 统计第一帧为旧数据，`fault` 统计状态 1 或 3，`rail` 统计压力或温度全零或满码，`mismatch` 统计双读压力差过大或温度码不一致，`late` 统计双读达到 20 ms 被拒收。计数包含启动阶段。
- `feedback_ok` 表示最近的 50 Hz 反馈可用，`held` 表示该窗口沿用旧反馈，`flat2s` 表示空速超过 2 秒没有变化，仅作观察。诊断只读快照，不增加 I²C 请求。空速为 0 不能单独证明校零成功或传感器在线。

控制模式调试：整数 SD 参数 `usb_control_mode_debug` 默认 0，设为 1 后立即启用 `printControlMode(int enabled)`，打印 `initializeInitialControlMode()` 涉及变量的当前值：currentFlightMode、previousFlightMode、activePitchController、previousPitchController、mixerStrategyCommand、configurationControlScale、configurationAngle（rad）、brakeEnabled、controlModeChanged。FlightMode 数值 0/1 分别表示手动/增稳；PitchController 数值 0/1 分别表示 PID/INDI。仅通过 USB 发送，忙时跳过，参数沿用 SD 延迟保存。

各控制环分别用本机积分增益控制。将对应增益设为 0 后，该环下次计算时清除历史并停止积分。滚转和俯仰的内、外环各有独立增益。参数名称和适用范围见[各环积分增益](../../docs/control-architecture.md#各环积分增益)。

积分限幅：`i_limit_roll_angle`、`i_limit_roll_rate`、`i_limit_pitch_angle`、`i_limit_pitch_rate`、`i_limit_FLAP_RATE` 限制对应控制环乘 Ki 之前的误差积分，默认 0.8。`i_limit_yaw_rate` 限制乘 Ki 后的 I 项输出，默认 0.1。六项均为 float32 SD 参数，可设范围为 0～10，限制范围为各自参数的正负值，下一控制周期生效，并使用现有延迟保存机制。六路构型角速度环共用 `i_limit_FLAP_RATE`，积分历史各自独立。旧公共 `i_limit` 已移除，加载时跳过，新项缺失时使用各自默认值，迁移保存时写入新项并移除旧项。偏航的新控制律直接相加 FF、P、I、D，不再整体乘 0.573；原有同名增益和 `i_limit_yaw_rate` 已保存值仍会恢复，不自动换算，需要按新尺度检查实际参数。空速 PI 仍独立限制最终 I 项为 ±0.3。

Debug 组保留 `usb_*_debug` 参数名以兼容已有 SD 文件，所有调试文字（含命令链、传感器链及 `debug_print` 函数）只发往 USB。诊断先组装完整帧，等当前周期报文发完后再出队，每次非阻塞发送最多 64 字节。命令、参数和文件回复优先。USB 会话切换、拥堵或处理命令时可丢弃排队的诊断，队列满时跳过新诊断。X6 带宽留给协议数据。

`debug_print` 中所有打印函数均接收 `int enabled=0`，仅参数为 1 时打印。`Telemetry` 统一每 100 ms 调用一次 `runDebugPrints()`，各打印函数直接读取最近发布的状态快照。USB 忙时可能跳过本次输出。下表列出本机 SD 整数参数。所有开关默认 0、仅接受 0/1、立即生效并沿用 SD 延迟保存；地面站动态读取参数表，无需为新开关增加固定界面项。

| SD 参数 | 打印入口 / 内容 |
| --- | --- |
| `usb_actuator_output_debug` | `printActuatorOutput`，五路最终 PWM |
| `usb_control_mode_debug` | `printControlMode`，控制模式与算法选择 |
| `usb_airspeed_debug` | `printAirspeed`，空速及采样诊断 |
| `usb_radio_debug` | `printRadioData`，遥控 PWM |
| `usb_desired_state_debug` | `printDesiredState`，物理目标 |
| `usb_configuration_debug` | `printConfigurationData`，IMU 构型角与角速度 |
| `usb_pid_debug` | `printPIDoutput`，PID 输出 |
| `usb_servo_commands_debug` | `printServoCommands`，执行器 PWM 的简要格式 |
| `usb_loop_rate_debug` | `printLoopRate`，周期及 IMU 至 PWM 的耗时（μs）、错过的调度次数、日志队列满次数、日志写入错误及十三个任务的最小剩余栈（32 位字） |
| `usb_gyro_debug` | `printGyroData`，角速度（rad/s） |
| `usb_accel_debug` | `printAccelData`，加速度（m/s²） |
| `usb_attitude_debug` | `printRollPitchYaw`，姿态角（rad） |
| `usb_quaternion_debug` | `printQuaternion`，四元数 |

`printLocalThrottle` 及旧参数 `usb_throttle_debug` 已删除，查看实际油门输出使用 `usb_actuator_output_debug`。旧 SD 文件中的删除项按现有迁移流程跳过，新项缺失时保持默认 0，迁移保存时移除旧项并补齐新项。

## 遥控器参数映射

CH5～8 默认均不绑定。主机以 SD 参数 `flight_mode` 选择手动（0，默认）或增稳（1），从机仍跟随主机命令。升级旧卡时保留已有 CH6～8 映射，CH5 留空。每路由只读的 `RCn_TUNE_KEY/LOW/HIGH/LEVELS` 四项描述，通过 `GCS RC_MAP` 整组更新。KEY 为参数名 CRC32 的低 31 位，0 表示未分配。旧卡缺少 LEVELS 时沿用 0。其他字段缺失、范围不合法、键冲突或目标不可用时停用对应映射。控制器调参只接受立即生效的 Control、Attitude、Configuration、INDI、Airspeed 组的 SD 浮点或整数参数，排除空速上下限、升降舵行程和 PWM 标定斜率。

LEVELS 为 0 时使用参数原来的调节方式。指定档数 N（2～65535）时，先把通道输入从 [−1,1] 转为 [0,1] 的位置 t，再用 `round(t × (N−1)) / (N−1)` 选择最近的档位。两个端点都包括在内，正好在两档中间时选择靠近 +1 的一档。实际可达档数受接收机分辨率限制。浮点保留该档的小数，整数再四舍五入。0/1 开关保留固定阈值。

地面站只有在锁定时才能改动映射。固件持有维护锁直至本次保存及应用结束，失败时也会释放维护锁。解锁后仍可使用原有映射。保存映射时按当前有效通道值计算参数，和映射一起写入同一份快照。启动时无可用 SD 卡且已开启保存时，映射先在内存生效，沿用普通参数的 SD 保存、失败通知和 2 秒重试流程。已挂载的卡写入或校验失败时仍拒绝整组变更。关闭 SD 保存时只更新内存。开机、保存时无信号或信号恢复后，第一帧有效输入立即生效，不需要重新拨杆。之后连续参数以归一化输入在两端之间线性插值，变化小于 0.006 时忽略抖动，中点和端点仍可精确到达。多值整数参数先线性插值再四舍五入，恰好半整数时向远离零的方向取整。允许反向端值和等值端点。新选目标两端均使用地面站缓存的当前值，收到相同端值后各杆位均映射为这一值。范围为 0～1 的整数开关沿用原阈值，刹车为 0.2，其余为 0。后续拨杆变化由 Parameters 对同一份 CH5～8 快照进行校验和换算，整批提交并只登记一次 SD 延迟保存。Flight Mode Manager 等提交完成后再发布本次控制目标。使用示例见[地面站说明](../../tools/ground_station/README.md#通过遥控器修改参数)。

## 当前控制参数单位

升降舵 `indi_pitch_up_deg`、`indi_pitch_down_deg` 默认分别为 15°、20°，副翼 `ibs_roll_up_deg`、`ibs_roll_down_deg` 默认分别为 12°、24°。从中立位置量到上下端点，按度填正数，允许小数，最大 90°。例如上偏 17.5° 就在上偏参数填 `17.5`。控制器在限幅和归一化前转为弧度，舵效单位不变，舵面限速仍为 rad/s。详见[升降舵三点标定](../../docs/indi-variable-naming.md#升降舵三点标定)。

旧参数文件中这四项的 `_rad` 字段由 SD、地面站和 HIL/SIL 导入程序按名称转换为度。不要同时提供新旧字段。在线 PARAM SET 使用新的 `_deg` 字段。

## 换算表达式与参数说明

其他以弧度为单位的角度、角速度限值和积分限幅直接用 `Units::toRadians(原度数)` 表达。按角度倒数定义的增益使用 `分子 / Units::toRadians(1.0f)`，不能把增益本身直接传入 `toRadians`，否则换算方向相反。例：`Kp_roll_rate = 0.003 / Units::toRadians(1.0f)`，上限为 `0.2f / Units::toRadians(1.0f)`；`Kff_pitch_rate = 0.01 / Units::toRadians(1.0f)`；`k_Clp = 0.0003125 / Units::toRadians(1.0f)`。参数表说明同步列出这些默认表达式，数值列仍按实际浮点值传输。

## 三机同步列表

同步资格只取决于存储介质。169 个 SD 字段可选，12 个 EEPROM 字段只保留在本机。地面站参数页将 RC tuning 并入 Radio，仍由 RC_MAP 维护映射。同步时按字段分别发送，接收方须锁定才接受绑定变更。新目标通过原有的映射检查后，等待新的本机遥控输入再调值。PWM 端点和方向仍经过接收方的合法性检查。

每台飞机独立勾选最多 32 个参数，列表仅决定从本机发起的写入。首次没有有效的本机列表时仅勾选 `flight_mode`。手动取消它并保存后，重启仍取消。手动勾选立即广播本机当前值，开机恢复和取消勾选不广播。地面站写入、批量恢复和遥控调参在原有的数值变化判断通过后，把已勾选项标成待发送。32 个名额共用一个 32 位待发送标记表。收到同名参数只修改数值，不改变本机列表，不回传。不做跨机列表比对或离线补发。

列表由 Storage 随 SD 参数合并保存。根目录 `psync0.bin` 和 `psync1.bin` 轮换写入，每份只含格式标记、写卡序号、0～32 个参数编号和 CRC32，共 12～140 字节。启动读最新有效副本，旧版共享列表文件不参与恢复。参数实际值仍来自 `params.cfg`。关闭 `sd_param_save_enabled` 时仍然读卡，本次修改仅在内存中生效。操作见[地面站说明](../../tools/ground_station/README.md#三机共同调参)。

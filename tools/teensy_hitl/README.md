# CoFly HITL

机间链路统一为 [CAN FD](../../src/links/README.md)。HIL 使用实板 CAN3，SIL 使用内存 CAN 邮箱。切换到此版本时，主机锁步 MEX、SIL DLL 和参与 HIL 的固件须同步更新。多机每步核验各从机的广播，A 计算后逐机发送指令，从机在核验后执行本机控制。每个掩码位依次对应 B～G。

[buildHIL](buildHIL.m) 编译主机代码并按机数生成模型。[initHIL](initHIL.m) 设置仿真参数并打开模型。运行 [本机 SIL 闭环](#本机-sil-闭环) 时选择 `TargetEndpoint='sil'`、`Plant='flexible'`，并导入[三机空速闭环参数副本](plants/flexible/params/)。机数由主代码的 `COFLY_AIRCRAFT_COUNT` 决定，改变机数时请同步检查 [虚拟参数导入](#虚拟参数导入)。

| 用途 | 章节 |
|---|---|
| 日常运行 | [首次构建](#首次构建) · [常见问题](#常见问题) · [切换对象和机数](#切换对象和机数) · [有线台架](#有线台架) |
| 了解工程 | [目录与产物](#构建输出和目录) · [板端源码和专用库](#板端源码和专用库) · [锁步通信](#锁步通信) |
| 柔性模型 | [运行与读图](#柔性模型) · [重建数值表](#从只读来源重建数值表) · [MATLAB 与 C++ 对照](#动力学源码对照) |
| 复测与查证 | [独立回归](#独立回归) · [验收总表](#验收总表) · [数值验收](#数值验收) |
| 附录 | [迁移对照](#迁移对照) · [实施记录](#实施记录) · [迁移与验收提示词](#迁移与验收提示词) · [输入文件校验清单](#输入文件校验清单) |

## 首次构建

把 CoFly-Autopilot 源码复制到新电脑。保留完整的 [src](../../src) 和本目录的源码、模板及数值表。无需复制 `build/`、`_work/`、`runs/` 或外部 Tony 工程。

`buildHIL`、`initHIL`、Simulink 运行和自动 Python 回环均不依赖 `verification/`。命令行也可使用 `python scripts/run.py build` 完成构建，或在已有 MEX 时用 `python scripts/run.py models` 重新生成模型。

本机已验证 Windows x64、MATLAB R2025b、Simulink、DSP System Toolbox 的 UDP 模块、Aerospace Blockset 的 Pilot Joystick 模块、MinGW 8.1.0 及 Python 3.13。新电脑需要能用的 C 和 C++17 MEX 编译器，以及 PATH 中 Python 3.10 或更新版本。回环使用 Python 标准库。首次安装编译器后，必要时执行 `mex -setup C` 和 `mex -setup C++`。

将 MATLAB 当前文件夹设为 `tools/teensy_hitl`，执行

```matlab
buildHIL
initHIL
```

点击打开的 Simulink 模型中的 **Run**。默认运行 24 秒的 `script / pitch_step` 俯仰阶跃。无需另开终端。运行结束检查 `CoFlyLockstepTrace.Completed` 和 `CoFlyLockstepTrace.PlantSteps`，两者应为 12000，`Failure` 为空。结果和本机服务日志在 `runs/`。

|什么时候运行|入口|完成的工作|
|---|---|---|
|首次使用、更换电脑、更改机数或更新源码和模板|[buildHIL.m](buildHIL.m)|检查本机工具，编译主机 C/C++ 模块，生成匹配机数的脚本、遥控和标定模型，编译模型并检查回环端点及代数环|
|每次开始仿真或改变场景、参数、对象、输入和端点|[initHIL.m](initHIL.m)|读取机数和已构建文件，设置初值、配平、控制指令、仿真时长、遥控校准和网络端点，打开模型。不会重编译或生成 SLX|
|需要主代码固件时|用户单独操作 PlatformIO|自行编译和烧录。两个 MATLAB 入口均不调用 PlatformIO|

再次运行 `buildHIL` 前，先保存并关闭已打开的 HITL 模型。生成器在工作目录暂存模型，检查通过后发布到 `build/models/n<机数>/`。缺失模型、机数或 MATLAB 版本不匹配时，初始化会提示重新构建。请在 [host/templates](host/templates) 或 [生成脚本](scripts/buildFleetDiagram.m) 中维护结构改动。

## 板上 HIL 和本机 SIL 的控制任务

实飞与 HIL 使用同一个 [FreeRTOS 入口](../../src/tasks/freertos.cpp)。HIL 在板上创建实际控制线程，由会话任务在协议允许的阶段唤醒，PC 暂停时控制器不继续积分。SIL 在本机同步调用同一组任务处理函数。两者使用相同的 CAN FD 帧校验、虚拟锁定与 PWM 返回协议。HIL 不初始化舵机或驱动 FlexPWM。各模式的时钟、输入与任务差异见[运行架构](../../docs/architecture.md#实飞hil-与-sil-的共用范围)。

完成本机 SIL 构建后，可在仓库根目录执行 `python tools/testing/rtos_replay/sil_lockstep.py`。该测试加载当前机数的 DLL，建立虚拟 CAN 总线并运行两轮会话，检查状态帧（三机 32 字节，其余 24 字节）、32 字节指令帧、重复请求、虚拟锁定和逐步 PWM 一致性。它不依赖实板或 Simulink 模型。

## 本机 SIL 闭环

三机柔性对象可在本目录运行 [runRollIbsSil](runRollIbsSil.m) 比较等效 PID、分段 PID 和增量式反步法。更新飞行日志字段后先运行 `buildHIL` 同步编译通信 MEX 和 SIL 节点。脚本显式选择本机 `sil`，只在内存中切换主机参数，结果与曲线见 `runs/`。测试条件见[三机 IBS](../../docs/roll-ibs.md)。

在 [initHIL.m](initHIL.m) 的 `[2]` 选择端点。三种方式共用同一套模型、场景、UDP 协议和日志。

|TargetEndpoint|谁计算 PWM|适用范围|
|---|---|---|
|`'sil'`（默认）|本机编译的主工程 C++ 控制律|无飞控时验证控制响应、机间协同和参数影响|
|`'loopback'`|[mock](host/mock/mock_boards.py) 按机号和拍号给出预设值或配平值|通信、故障注入和对象回归，不能判断闭环收敛|
|`'bench'`|有线连接的实物飞控|核对实板执行和物理链路|

[本机编译脚本](host/sil/build.py) 直接编译 [姿态控制](../../src/control)、[空速控制](../../src/airspeed)、[混控](../../src/mixer)、[机间通信](../../src/links) 及 [HIL 会话](../../src/hil) 等源码。更新控制律、默认参数或机数后重新运行 `buildHIL`。主机编译使用 64 位 Python 和 MATLAB 的 C++17 编译器，不生成 Teensy 固件。

每次 Run，[Python 服务](host/sil/sil_boards.py) 按机号加载独立的 [C++ 实例](host/sil/node.cpp)，接入同一条虚拟 CAN 总线。各机独立保存参数、积分器和滤波历史。每拍由 [hil_runtime.cpp](../../src/hil/hil_runtime.cpp) 按 2 ms 逻辑步长调用实飞的快照发布、控制和混控函数。状态帧按新 IMU 发布，A 按混控结果逐机发送指令。停止后进程退出。READY 行所示目录的 `sil.json` 记录每机实际计算次数 `cycles`、提交应答数、参数应答数及错误。

SIL 不接触实板、SD 卡、EEPROM 或真实舵机，不能验证 Teensy 执行时间、CAN 电气特性或网线丢包。PC 和 Teensy 的浮点结果也可能有差异。判断跟踪效果请查看各机滚转、指令和 PWM。完成拍数只说明会话正常推进。

### 常见问题

- **需要重新生成柔性模型基准吗？** 日常运行使用包内的数值表。要重建物理对照基准时，按照 [基准重建步骤](#从只读来源重建数值表) 准备输入。
- **initHIL 报缺少本机模块或模型。** 关闭已打开的 HITL 模型，在本目录重新执行 `buildHIL`。若报同名 MEX 冲突，用 `which cofly_rt_lockstep_sfun -all` 检查是否同时加载其他副本。
- **本机服务启动失败。** 确认 Python 为 64 位且版本至少为 3.10。SIL 和 mock 使用同一组回环端口，先停止自己启动的占用实例。仅当手动启动 mock 时才将 `AutoStartMock` 改为 `false` 并重新执行 `initHIL`。
- **只想做很短的启动测试。** 将 `ScenarioMode` 设为 `'hold'`。默认 `pitch_step` 在第 6 秒抬头，仿真时间须大于 6 秒。只需测试滚转时可选 `'roll_step'`，第 1 秒开始阶跃。

## 切换对象和机数

只在 [aircraft_config.h](../../src/config/aircraft_config.h) 修改 `COFLY_AIRCRAFT_COUNT` 的十进制整数值，随后执行 `buildHIL`。不需要在 MATLAB、Python 和 PlatformIO 里分别填机数。在 [initHIL.m](initHIL.m) 顶部选择对象和输入，再执行该脚本。

```matlab
hilCfg.Plant = 'flexible';          % 'multibody' 或 'flexible'
hilCfg.ControlSource = 'script';    % 'script'、'rc_joystick'、'rc_test'
hilCfg.TargetEndpoint = 'sil';      % 'sil'、'loopback'、'bench'
```

以三机为例，`multibody` 对应 `CoFly_multibody_3_RT.slx`，`flexible` 对应 `CoFly_flexible_3_RT.slx`。遥控模型增加 `_RC` 后缀，标定模型名为 `Test_RC_Joystick.slx`。默认构建同时生成两种可用对象，切换时只需运行 `initHIL`。三机多体保留原 8DOF 模型和制导占位。柔性对象来自 Tony 的独立移植，见 [flexible 教程](#柔性模型)。

|主宏|板序与连接|multibody|flexible|每拍通信轮数|完整退出掩码|
|---|---|---|---|---|---|
|1|A|支持|缺单机构型|3|1|
|3|A 接 B、C|支持|支持|9|7|
|5|C 再接 E|支持|支持|14|31|
|7|D 接 F，E 接 G|支持|直接报错|19|127|

主代码仅接受表中机数。`flexible` 仅有三机和五机的完整数值表，选择其他机数会在加载模型前报错。A 为中心，左侧 B、D、F，右侧 C、E、G。每机 7 个观测、5 路 PWM，共用 8 路遥控输入。单机每拍执行 PREPARE、RUN、COMMIT。多级连接先从外向内汇总，再由 A 向外逐级转发。回环 IP 从 127.0.0.2 起连续分配，台架从 192.168.10.10 起。

**多体模型的适用范围**　非三机用 [coflyFleetParameters.m](host/initialization/coflyFleetParameters.m) 从原配平模板建立 6 个基体自由度和每铰链一个滚转自由度，状态长度为 2 × (5 + 机数)。外侧节点沿用同侧机体、铰链、气动系数与推进参数，侧力耦合使用同一层的左右铰链角，缺侧按零处理。初值来自三机配平模板。尚未对每种机数独立配平或实测标定。仅三机多体有制导占位接口，其他模型保持 GuidanceMode=0。

## 虚拟参数导入

首次使用先关闭已打开的 HIL 模型，在 MATLAB 运行一次 `buildHIL`。仅 `bench` 需要每块飞控使用支持导入的 `teensy41_hil` 固件。执行一次 `initHIL` 打开模型后，**修改并保存各机的 `params.cfg`，直接点 Run 即可**。切换模型、端点或导入开关时再执行 `initHIL`。

在 [initHIL.m](initHIL.m) 的 `[2]` 和 `[13]` 中选择以下设置。

```matlab
hilCfg.TargetEndpoint = 'sil';    % 实板改为 'bench'
hilCfg.VirtualParamImport = true;
```

- 开启导入后，初始化程序按 `hilCfg.Plant` 自动读取 `plants/<Plant>/params/<机号>/params.cfg`，无需另选文件夹。当前 `flexible` 使用 [A 机](plants/flexible/params/A/params.cfg)、[B 机](plants/flexible/params/B/params.cfg) 和 [C 机](plants/flexible/params/C/params.cfg) 的空速闭环参数表。示例使用增稳模式、零构型偏角，刹车关闭。当前仿真通过主机的 `flight_mode`、`configurationAngle` 和 `brake_enabled` 参数设置这三项。所选模型缺表或机数不符时，初始化会报告具体文件和错误。
- 当前三份 flexible 参数表各有 162 项。每机仅存本机 `ibs_roll_eff`，旧表按机号迁移。新增 PID 目标限幅、INDI 外环、IBS 增益及指令模型共 11 项，旧表缺项时采用原代码常量。`ibs_roll_segment_length_m` 是 BA、AC 共用的机身中心距，旧文件缺少该项时采用 1.5 m。旧表的 PWM 斜率会被忽略，INDI 和 IBS 的上下偏角均按度填写正数。旧版四个偏角参数的 `_rad` 字段会自动换算为 `_deg`，舵效和限速单位不变。只调数值时保留原来的机数、机号、`COUNT`、参数名和类型。缺少整组新版 IBS 标定的旧表可按固件默认值导入，只缺部分标定会拒绝导入。升级时请同步更新参数表和 SIL 模块或台架固件。
- 增稳模式下，反馈有效且油门杆量大于 0.02 时，[主机空速控制器](../../src/airspeed/throttle_controller.cpp) 根据杆量在 `airspeed_min` 至 `airspeed_max` 之间线性设置目标空速。默认限制 10～20 m/s，杆量 0.30 对应 13 m/s，0.35 对应 13.5 m/s。IBS 和 INDI 计算舵效时也使用该上下限，直通油门时依然有效。此时脚本指定的杆量和最终输出的油门可以不同。
- 设为 `false` 时，SIL 使用主代码编译时的默认值，实物板启动时读取 SD 参数，没有有效表时使用板载默认值，机号仍由板端配置决定。
- 设为 `true` 时，[初始化](host/initialization/coflyReadFlightParams.m) 一次性读取参数表并验证 CRC32。点击 Run 使用内存中的版本，不再读文件或修补旧校验。单机文件上限 16 KiB。
- 运行时在普通[地面站](../ground_station/README.md)刷新端口，用「+」分别连接 A、B、C，选择相应的 `HIL · A` 或 `SIL · A` 等本地端口。参数在两个完整控制拍之间由目标机校验，确认后才更新电脑文件。每机 `sd_param_save_enabled` 独立，HIL 沿用各板设置，SIL 初值为 1。为 0 时修改仅在本轮有效，重新开启不会自动补写此前修改。修改开关本身只在本次运行生效。不会覆盖被外部改动过的文件。
- `CL_RT_FlightParams` 是已保存的参数，`CoFlyParameterChanges` 逐条记录拍号、机号、内容和是否写入电脑。脚本杆量和接收机映射在 initHIL 时生成。若要按新标定重新生成输入，重新执行 initHIL。
- `hilCfg.RadioRate_Hz` 默认 100 Hz。仅 A 机收到新接收机帧时才推进实飞 Radio 滤波和归一化。两帧之间保持历史量。脚本角度是场景期望，实际控制目标受整数通道、滤波、限幅及模式影响，请查看 Logger 的 `targets.*`。
- 每次点击 **Run**，主机先确认所有节点都支持导入，再经本机或台架 UDP 按机号分发。各节点在控制器复位前校验完整表和参数范围，只在 RAM 中生效。全部确认后才进入控制计算。错机号、缺项、非法参数、旧固件或传输失败均中止本次会话，不自动改用其他参数。三机全部确认时 `CoFlyLockstepTrace.VirtualParamMask` 为 7。
- [板端导入程序](../../src/hil/hil_virtual_params.cpp) 不调用 `PARAM SET`、SD 或 EEPROM 保存，禁止导入机号、校准和需重启的字段。和 HIL 原有启动逻辑一致，机间调试输出 `usb_commandlink_debug` 和 `usb_sensorlink_debug` 固定关闭。正常退出、故障、检测到断线或超时后恢复原值。强制停止若没有送达 ABORT，板端空闲超时为 120 秒。断电清除临时参数，下次 Run 重新发送。原有 HIL 日志仍可单独写入 SD。
- 运行记录的 `Endpoint` 和 `FlightParams` 保存端点和主机读取的参数。板端原始 PWM 见 `Trace.PwmUs`。主机按各机实际行程、方向和模式还原归一化控制量，模型计算舵面偏转角。使用 `loopback` 时关闭导入，`rc_test` 跳过导入。

## 舵面角度与 PWM

在 multibody 和 flexible 生成的脚本、遥控模型中，双击顶层 **Surface_angles** 可以查看行程。第二个参数在 multibody 中为 `[12 24 15 30]`，在 flexible 中为 `[12 24 20 20]`。四个数依次为副翼上偏、下偏、升降舵上偏、下偏的正幅值，单位为度。每个模型独立保存，重新生成时由 [addSurfaceModel.m](scripts/addSurfaceModel.m) 写入。`initHIL` 不覆盖这组参数。

|舵面|上偏端点|中立|下偏端点|
|---|---:|---:|---:|
|左、右副翼|−12°|0°|+24°|
|multibody 升降舵|−15°|0°|+30°|
|flexible 升降舵|−20°|0°|+20°|

上表为对象的机械行程。三机默认 INDI 参数按上偏 15°、下偏 20° 解释 PWM，控制器上偏标定与 flexible 对象的 20° 有差异。复现历史 ±20° 标定时需使用原试验参数。

HIL 和 SIL 共用 [PWM 逆换算和角度计算](plants/surface_mapping.h)。每架飞机单独取握手报告的通道参数，启用虚拟导入后使用导入完成时返回的参数。下偏为正，安装反向只在 PWM 逆换算中处理一次。

- 三点模式按 PWM 所在区间取行程。高于中立时用 `max − trim`，低于中立时用 `trim − min`。计算 `u = rev × (PWM − trim) / 行程`，零行程返回 0。
- 两点模式按 min/max 恢复 0 到 1 的指令，反向通道先取补数。双向舵面以区间中点为零，用 `2u − 1` 表示带符号的偏转。油门使用 0 到 1。
- [Surface_angles](plants/surface_sfun.c) 将归一化舵面指令限制在 [−1,1]，负指令乘上偏行程，正指令乘下偏行程，输出弧度。方向舵只记录原始 PWM。计算过程中不重新生成整数 PWM。

举例，副翼的 min/trim/max 为 1210/1450/1570 μs，rev 为 −1。1500 μs 时 `u = −50/120`，得到 −5°。1300 μs 时 `u = 150/240`，得到 +15°。

`out.surfaceInputLog.Data` 每行依次为所有飞机的左副翼、所有飞机的右副翼、所有飞机的升降舵（rad），最后为所有飞机的归一化油门。每组内按 A、B、C… 排列。第 k 拍的输入对应 `CoFlyLockstepTrace.PwmUs(:,:,k)`。取前 `Completed` 行可排除仿真终点的保持采样。

```matlab
n = CL_RT_Count;
k = 1:CoFlyLockstepTrace.Completed;
% A 机左副翼、右副翼、升降舵的目标偏转量，相对中立，单位度
anglesA = rad2deg(out.surfaceInputLog.Data(k, 1 + [0 n 2*n]));
```

## 舵机动态

两种对象均采用 2 ms 固定步长。令 r[k] 和 y[k] 分别为相对中立的目标偏角和实际偏角，单位 rad。各机各舵面独立保存状态，初始偏角和延迟历史为零。每次成功推进动力学后才更新一次舵机。脚本、遥控器和 flexible 的离线回放使用相同的对象实现。

- **flexible 全部舵面** 通过 [ServoDelay.h](plants/flexible/ServoDelay.h) 分别延迟 10 ms（5 拍）。从 0 ms 开始的阶跃在 10 ms 时进入各自的一阶环节，12 ms 时首次记录非零偏转。左右副翼使用 [AileronServo.h](plants/flexible/AileronServo.h)，时间常数为 15 ms。零阶保持离散化系数为 1 − exp(−2/15)，首次非零偏转达到阶跃幅值的 12.48%。
- **flexible 升降舵** 在延迟后使用 [ElevatorServo.h](plants/flexible/ElevatorServo.h) 的 15 ms 时间常数和后向欧拉递推，y[k+1] = y[k] + (2/17) × (r[k−5] − y[k])。20° 为相对配平的单侧行程。导入 flexible 随附的 A、B、C 参数后，INDI 升降舵估计延迟 `indi_pitch_servo_delay_ms` 为 10 ms，时间常数 `indi_pitch_servo_tau_ms` 为 15 ms。模型和估计器分别配置，修改其中一项不会自动修改另一项。
- **multibody 副翼和升降舵** 继续使用 [servo_dynamics.h](plants/servo_dynamics.h)，无纯延迟，时间常数 20 ms。零阶保持离散化系数为 1 − exp(−2/20)，阶跃后 2 ms 达到 9.52%，20 ms 达到 63.21%。
- **flexible 油门** 通过 [ThrottleActuator.h](plants/flexible/ThrottleActuator.h) 独立更新每台发动机。使用与副翼相同的 10 ms 纯延迟和 15 ms 一阶惯性，初始推力与延迟队列均取配平推力。0 ms 输入阶跃，10 ms 时推力仍是初值，12 ms 时首次变化。multibody 油门保持原有处理。

- `out.surfaceInputLog.Data` 记录舵机前的目标偏角和归一化油门。
- multibody 的 [Servo_dynamics](plants/multibody/cpp/simulink/servo_sfun.c) 输出到 `out.surfaceActualLog.Data`，列序和单位与目标相同。
- flexible 在 [Actuator.h](plants/flexible/Actuator.h) 中分别更新副翼、升降舵和推力。实际偏角加上公共配平角后得到绝对舵角，`out.actuatorLog.Data` 按每机左副翼、升降舵、右副翼记录，单位为度，最后各列为各机实际推力（N）。用 `surfaceInputLog` 回放时无需另加延迟。

舵机动态改动后须运行 `buildHIL` 更新 MEX 和模型。不同舵机设置下的闭环试验见[实施记录](#实施记录)。

## 有线台架

在 [initHIL.m](initHIL.m) 中将 `hilCfg.TargetEndpoint` 设为 `'bench'`，再运行 `initHIL`。实板模式不会启动 Python 模拟器。返回无板闭环时改回 `'sil'`。

| 模式 | 电脑 IPv4 与 UDP 端口 | 三机 A / B / C 的 IPv4 | 板端 UDP 端口 |
|---|---|---|---|
| `sil` 或 `loopback` | `127.0.0.1:24550` | `127.0.0.2` / `.3` / `.4` | `24551` |
| `bench` | `192.168.10.1:14550` | `192.168.10.10` / `.11` / `.12` | `14551` |

手动停止台架仿真时，电脑从 `192.168.10.1:14552` 发送结束当前会话的 ABORT，避开 Simulink 仍在使用的 `14550`。板端仅接受该备用端口的结束请求。

主机设置见 [coflyRtConfig.m](host/interfaces/coflyRtConfig.m)，板端来源限制见 [hil_config.h](../../src/config/hil_config.h)。用独立的有线网络连接台架。若 Wi-Fi 与有线口共用网段，先核实发往各板的路由和源地址，特别要注意 Wi-Fi 网关也使用 `192.168.10.1` 的情况。

| 现象 | 检查项 |
|---|---|
| `WinError 10049` | 确认有线口实际拥有 `192.168.10.1`。仅选择网卡无法绑定一个未配置的本机地址。 |
| ARP 有应答，握手没有完成 | 检查板号、固件环境和 UDP 端口。ARP 只确认了局域网中的地址映射。 |
| `HELLO` 返回 `Contract=2` | 对照 [板端握手逻辑](../../src/hil/hil_session.cpp) 检查步号、载荷长度、步长、Schema、时基、机数和节点身份。此错误发生在返回 `HELLO_ACK` 之前。 |
| 无法判断是否跑完 | 核对 `CoFlyLockstepTrace` 的 `Completed`、`PlantSteps`、`Failure` 和 `Aborted`。完整退出掩码见[机数表](#切换对象和机数)。 |

板端在应答中报告固件版本，主机保留 Schema 校验，忽略固件版本号和旧参数指纹。虚拟参数导入通过应答中的能力位判断是否可用。

**通过 USB 查看三机姿态和调参**　在普通地面站选择 A 板串口，可另开标签连接 `HIL · A` 等本地端口。A 板报告本机姿态、角速度、空速、八路遥控输入及机间链路收到的 B、C 滚转和俯仰。USB 连接从机时不补造上游姿态。未注入的物理测量留空。旧版 `--hitl` 入口也支持新协议。

使用 USB 运行中调参时，更新主机通信 MEX 和所有板的 HIL 固件。所有节点声明支持后，主机在非日志拍的 COMMIT 轮询 USB 修改请求。收到请求后，下一拍 PREPARE 前与本地端口共用 TUNE，主机按保存开关更新电脑文件，再由 COMMIT 将结果回送给 USB。未导入电脑参数时只改会话内存。实板 EEPROM 和 SD 参数不参与运行中的写入。停止后 USB 自动切回实板参数表。

## 构建输出和目录

|位置|内容|
|---|---|
|[host](host)|输入、网络、协议、初始化、模型模板和模拟器|
|[host/sil](host/sil) 和 [host/mock](host/mock)|本机飞控适配与 UDP 服务，以及独立的预设 PWM 测试服务|
|[plants/multibody](plants/multibody)|多刚体求解器、配平、模型参数和 Eigen 头文件|
|[plants/flexible](plants/flexible)|柔性对象、3/5 机数据表、MEX 和 S-Function 源码|
|[plants/flexible/params](plants/flexible/params/)|flexible 的 SIL 和 HIL 参数表，每个机号目录各有一份 `params.cfg`|
|[scripts](scripts)|主机构建和批处理脚本。固件构建脚本独立保留，仅用户手动执行|
|`verification/`|历史验证源码，当前工程未包含。日常构建与仿真无需此目录|
|[lib](lib)|仅供手动编译 HIL 固件使用的 QNEthernet|
|`build/`|8 个主机 MEX、`sil/n<机数>/node_*.dll`、按机数分类的模型和构建记录|
|`_work/`|编译对象文件、临时模型和 Simulink 缓存。关闭模型后可以重新生成|
|`runs/`|运行结果、测试记录、可选的原始数值基准副本。日常构建不依赖旧记录|

[buildHIL.m](buildHIL.m) 分四步执行。

1. 检查运行环境与飞机数量。
2. 编译 UDP 通信模块 `cofly_rt_lockstep_sfun`、舵面换算 `surface_sfun`、多体舵机 `servo_sfun` 和 SIL 本机飞控动态库。
3. 编译 [multibody](scripts/buildMultibody.m) 和 [flexible](scripts/buildFlexible.m) 动力学模型，生成 `multibody_mex`、`multibody_sfun`、`fleet_sfun`、`flexible_mex` 和 `flexible_sfun`。
4. [生成并检查 Simulink 模型](scripts/buildHILModels.m)，核对[回环端点](host/interfaces/checkEndpoints.m)、模型编译和代数环。

第 2、3 步显示 MEX 进度。每编译一个源文件生成目标文件或构建一个最终 MEX，计为完成一项。SIL 单独报告源文件和实例数。第 3 步合并统计 multibody 和 flexible，切换模型时进度连续。

**回环边界**　两个本机服务都只监听 127.0.0.0/8。`sil` 自动启停，`loopback` 由 `AutoStartMock` 控制自动启停。bench 模式不会启动 Python 或上传固件。

## 板端源码和专用库

飞控端的 HITL 模块位于仓库根目录下的 [src/hil](../../src/hil)，配置见 [src/config/hil_config.h](../../src/config/hil_config.h)。主机端的 [Python 模拟器](host/mock/mock_boards.py) 在桌面仿真中由 [coflyLoopback.m](host/interfaces/coflyLoopback.m) 随模型启动，独立回归由 [scripts/run.py](scripts/run.py) 管理。模拟器启动时自动读取机数。

|PlatformIO 环境|编译 src/hil|[QNEthernet](lib/QNEthernet)|[TeensyDebug](../teensy_debug/lib/TeensyDebug)|
|---|---|---|---|
|teensy41（默认）|否|否|否|
|teensy41_debug|否|否|是|
|teensy41_hil|是|是|否|

两个专用库由 [platformio.ini](../../platformio.ini) 按环境从本地目录加载。只需构建普通固件时，在仓库根目录执行 `pio run -e teensy41`。单独使用 `python scripts/firmware.py` 默认构建三个环境，需要两个专用库都在。

## 锁步通信

下图以三机为例。每拍对应 2 ms 逻辑时间，收到三板的 `COMMITTED` 后才推进动力学。

```mermaid
sequenceDiagram
  participant S as Simulink
  participant H as PC 锁步 MEX
  participant A as A 中机
  participant BC as B 左机和 C 右机
  participant P as 被控对象
  P->>S: t_k 各机姿态、角速度、空速
  S->>H: 21 个量与 8 路指令
  H->>A: 1 PREPARE，含遥控
  H->>BC: 1 PREPARE，各自状态
  H->>A: 2 ARM_UP
  H->>BC: 3 TX_UP
  H->>A: 4 VERIFY_UP
  H->>BC: 4 ARM_DOWN
  H->>A: 5 RUN_A，返回五路虚拟 PWM
  H->>A: 6 TX_DOWN
  H->>BC: 7 VERIFY_DOWN
  H->>BC: 8 RUN_BC，返回十路虚拟 PWM
  H->>A: 9 COMMIT
  H->>BC: 9 COMMIT
  H->>S: 全部 COMMITTED，释放 15 路 PWM
  S->>P: 保持输入推进 2 ms，得到下一拍状态
```

### 从初始化到动力学推进

1. host/initialization/coflyRtInitWorkspace.m 配平并设置端点，host/interfaces/coflyRtConfig.m 保留 bench 配置。点击 Run，模型回调按所选本机模式启动 SIL 或 mock。独立 mock 回归由 scripts/run.py 管理。
2. scripts/buildHILModels.m 连接模型。host/protocol/runtime/cofly_rt_lockstep_sfun.c 处理 V2 握手和锁步。主机与板端均检查 Schema `0x43460004`。台架的每块板都要更新到同一版本的 HIL 固件。HELLO_ACK 载荷仍为 64 字节，按零基偏移计，16..19 为保留位，20..23 为固件版本号。主机不比较这两个字段的值，整帧 CRC 仍覆盖它们。机数、机号、步长、就绪状态、PWM 范围、PREPARE 摘要和 CAN 收发校验保持生效。
3. [src/hil/hil_session.cpp](../../src/hil/hil_session.cpp) 管理 bench 和 SIL 会话。hil_adapter.cpp 注入状态，hil_output.cpp 调用共享控制周期和虚拟限幅。SIL 通过内存队列交换实际机间帧，mock 仅模拟收发证据。CAN 直接传输 float32，角量使用 rad 或 rad/s。
4. [Surface_angles](#舵面角度与-pwm) 按归一化指令生成舵角和油门。plants/multibody/plant/trim/aircraft3HilState.m 生成每机 7 个量。plants/multibody/cpp 是原 8DOF、16 状态的 ode4 动力学源码。aircraft3HilNominalPwm.m 仅用于三机 mock 默认行程离线回放。
5. flexible 分支读 `build/models/n3/CoFly_flexible_3_RT.slx`、[Actuator.h](plants/flexible/Actuator.h) 和 [GeneralizedAlphaIterator.cpp](plants/flexible/Iterator/GeneralizedAlphaIterator.cpp)。三板中立值按柔性对象配平解释。切换对象时修改 `initHIL.m` 的 `hilCfg.Plant`。常规回环不依赖原 Tony 目录或旧交付包。

新增对象时保留各自状态与求解器，提供配平、reset、observe、step、诊断。只在提交后消费一次保持输入，输出按机号顺序排列的每机 7 个量。先对齐开环参考，再验证独立实例、复位、故障前末状态和重放。对象专用监视量分开记录。

**实板待验项目**　后续需逐板核验 ID、当前参数与通道方向、虚拟输出隔离、USB 数据与权限、板间通讯、断线恢复、板端控制执行时间、存储和调试栈余量，并独立标定推力曲线。

## 独立回归

以下命令记录历史回归流程。当前工程未包含 `verification/` 和两个专用回放模块。复现涉及离线回放的旧测试时，需要配套的验证源码和当时的回放模块。日常仿真请按[首次构建](#首次构建)操作。

```powershell
python scripts/run.py smoke
python scripts/run.py short --plant multibody
python scripts/run.py short --plant flexible
python scripts/run.py suite --plant multibody
python scripts/run.py suite --plant flexible
python scripts/run.py rc-check --plant flexible
```

`smoke` 使用与桌面一致的自动模拟器，连续两次启动各对象。其他回归由批处理单独管理模拟器，支持断包和原始数据检查。短测 5 秒应完成 2500 次提交。三机报告在 multibody.json 或 flexible.json，其他机数为 fleet.json。故障用例在第 4 拍缺末板的回复，主机只推进 4 步。若要从命令行调用统一构建，执行 `python scripts/run.py build`，它会在隔离 MATLAB 中调用同一个 buildHIL。

开发回归可运行 `python scripts/run.py counts` 检查机数约束。使用 `python scripts/run.py models --verify-count 5` 和 `python scripts/run.py smoke --verify-count 5` 仅在隔离副本上替换机数定义，使用已有 MEX 构建或测试指定机数。更多实测见 [验收总表](#验收总表)、[数值验收](#数值验收)、[迁移对照](#迁移对照)、[实施记录](#实施记录)。

## 柔性模型

### 主翼实测刚度

三机和五机共用[主翼截面定义](plants/flexible/cases/Geometry.cpp)。梁局部 x 轴沿翼展，y 轴沿弦向。主翼各梁均使用下列实测值，尾翼和机身沿用原有参数。

| 主翼参数 | 刚度（N·m²） | 截面柔度矩阵 C 的对角项（从 1 计） |
|---|---:|---|
| 展向弯曲 EIy | 40 | C(5,5) = 1/40 |
| 扭转 GJ | 70 | C(4,4) = 1/70 |
| 弦向弯曲 EIz | 200 | C(6,6) = 1/200 |

构型文件同时保存截面柔度、配平推力、公共舵角、初态和初始导数。改变主翼刚度时需同步更新截面柔度并用 [Trim::solve](plants/flexible/Initialization/Trim_Flight_Mode_Lnm.cpp) 重新求解 10 m/s 平飞配平。`buildHIL` 编译并使用已配平的构型文件。

| 构型 | 每机配平推力（N） | 公共舵角（rad） | 文件 SHA-256 |
|---|---:|---:|---|
| [三机](plants/flexible/data/case3.bin) | 0.332662465802 | −0.002768859499 | `3a5aa3e2d4e852675a71c67cfee5101acd6a5989e8f048b1b73fc91a972ba23f` |
| [五机](plants/flexible/data/case5.bin) | 0.332576056500 | 0.044222302117 | `1abbc33e05c387cd71bbab8ff356142d71b686256e0bb7490c5573f86db3eb16` |

### 白鹿原三机校正

三机 [12 月参数复核与所选方案](calibration/selected/README.md) 包括分段 PID 和 IBS + INDI。使用 [runFlightTuningSil](runFlightTuningSil.m) 复现阶跃、联合与升速，使用 [screenIbsSpeed](screenIbsSpeed.m) 从大到小检验同相增益。旧舵机的 30 ms 集总延迟与 50 Hz 更新保持由 [prepare_delay.py](calibration/prepare_delay.py) 分别生成在独立试验目录。俯仰 PID 下改变 INDI 的延迟参数不会改变舵机对象。

三机默认采用白鹿原柔性飞行辨识结果。六个平尾单元使用校正后的气动导数。三机文件在初始导数之后增加两个小端 double，依次为单机尾部质量变化量 −0.02004213663592209 kg、主翼梁中心局部俯仰和偏航附加惯量 0.0022565251461115414 kg·m²。加载器在节点质量装配后进行守恒重分配，配平初值已同步更新。五机文件格式不变。旧版三机 MEX 需要重新编译。

在本目录执行 `python calibration/build_probe.py` 和 `python calibration/install_case3.py` 检查已安装配平。仅在需要重新写入本次确定的参数时给后一条命令加 `--install`。完整分析用 `python calibration/reproduce.py --flights "飞行试验根目录"`，需要 Python、NumPy 和 MinGW-w64。该程序在 runs/bailuyuan_fit 中重建辨识输入和输出，不修改默认模型。IBS 阻尼对照见[三机工况](../../docs/roll-ibs.md)。

### 在 Simulink 中运行

先在 `tools/teensy_hitl` 目录执行 [buildHIL](buildHIL.m)。在 [initHIL.m](initHIL.m) 内选择下面的配置，然后运行该脚本并在打开的模型中点击 Run。

```matlab
hilCfg.Plant = 'flexible';
hilCfg.ControlSource = 'script';
hilCfg.TargetEndpoint = 'sil';
hilCfg.VirtualParamImport = true;  % 在 [13] 处修改，仅三机示例表
hilCfg.StopTime_s = Inf;
hilCfg.TriggerMode = 'auto';   % 'manual' 使用模型左上角 Trigger
hilCfg.TriggerTime_s = [];     % [] 沿用首个阶跃时刻，或填写非负仿真秒数
hilCfg.ScenarioMode = 'pitch_step';
hilCfg.GuidanceMode = 0;
```

脚本会初始化对应机数的 case 文件，从中读取配平推力和推力上限。上例使用三机“柔性1”空速闭环副本。五机需提供对应五份参数表，或关闭导入使用主代码默认参数。只检查对象在配平 PWM 下的响应时，改用 `loopback` 并关闭导入。改变机数后重新构建。仅调整场景或时长时重新运行 initHIL 即可。

自动模式下 [俯仰阶跃](host/initialization/coflyRtBuildRadioScenario.m) 默认从第 6 秒开始，第 15 秒回平。指定触发时间会整体平移阶跃。手动模式下双击 Trigger 拨到 ON，立即阶跃并在 9 秒后自动回平。提前拨到 OFF 会取消当前动作，OFF 后再次 ON 可重复。时间均为仿真时间，遥控器在下一有效帧采样。持续运行或手动触发时，默认按 1 倍实时速度限速。

| 时间 | 俯仰指令 | 油门杆量 | 目标空速 |
|---|---:|---:|---:|
| 0 至 6 秒 | 3° | 0.30 | 12.2 m/s |
| 6 至 15 秒 | 5° | 0.35 | 12.9 m/s |
| 15 至 24 秒 | 3° | 0.30 | 12.2 m/s |

#### 怎样看曲线

柔性模型将飞行状态、执行机构和柔性结构放在同一区域，计算耗时另列。机号顺序为 A 中机、B 左机、C 右机，五机增加 D 左外机和 E 右外机。双击「查看整拍耗时与重试」可在运行后查看整拍、分项耗时与重试次数。

|示波器|读数|对应记录|
|---|---|---|
|Attitude|各机滚转角、俯仰角、偏航角（deg）|out.wireLog|
|Body_rates|各机机体系 p、q、r（deg/s）|out.wireLog|
|Airspeed|各机空速（m/s）|out.wireLog 每机 7 列，最后一列为空速|
|ServoSetpoint|传给模型的左副翼、升降舵、右副翼（rad）和油门指令（0～1）|out.surfaceInputLog|
|Wing_deflection|主翼 13 或 21 个节点在 A 机结构系的右、前、上位移（m）。扣除整体平移、转动及名义几何，包含配平挠度|out.wingLog，左至右每节点 3 列，三机第 7、五机第 11 节点为原点|
|Internal_force、Internal_moment|主翼前 12 或 20 个梁单元的局部三轴内力（N）和内力矩（N·m）|out.beamLog，保留全部 30 或 50 个梁单元，每单元依次 Fx、Fy、Fz、Mx、My、Mz|
|Timing|上一步 Newton 迭代次数、动力学推进耗时、各板 UDP 事务耗时|out.diagLog 依次为完成步数、推进 ms、迭代次数。out.transportLog 为通信 ms，初始为 0。整拍看 CoFlyLockstepTrace.ClosedLoopMs|

模型中的 `[Demand]` 是归一化控制量，`[Targets]` 是动力学输入。`out.actuatorLog` 仍保留柔性模型内部的执行机构响应。`out.radioLog` 记录主机侧杆量，发给 A 机的八路接收机通道值（μs）见 `CoFlyLockstepTrace.ReceiverUs`。

### 用飞控日志分析控制器

保留 `AutoSaveLog=true`。停止后双击模型的 **打开 Flight Data Browser**，也可查看 `CoFlyFlightLogs.Files`。有限时长按会话归档。持续运行时，完整 50 Hz 日志直接写入运行目录各机的 `datalog.csv`。工作区按拍信号最多保留 15000 点，通信诊断保留最近 30～60 秒，首拍见 `FirstRecordedStep`。详见[浏览器说明](../flight_data_browser/README.md)。

第 0、10、20…拍的 COMMITTED 应答携带该机的 Logger 快照，主机只保存全部节点均确认的样本，频率 50 Hz。CSV 与实飞共用[列定义](../../src/logger/flight_log_fields.inc)。`CoFlyLockstepTrace.FlightLog` 按字段、飞机、样本排列，字段名见 `FlightLogColumns`。开启原始报文记录时，这些长应答单独放入 `FlightLogPackets`。回环 mock 没有真实控制器，不生成飞控 CSV。

执行 N 步会记录 N+1 个状态点，首点为初态。`out.radioLog` 和 `out.pwmLog` 的前 N 点是各拍的八通道指令和 15 或 25 路虚拟 PWM。第 k 拍的提交只会在下一状态点反映执行机构的变化。例子中按 MATLAB 从 1 开始的列号取左右翼尖向上位移。

```matlab
plot(out.wingLog.Time,out.wingLog.Data(:,[3 end]))
xlabel('时间 (s)'); ylabel('翼尖向上位移 (m)'); legend('左','右'); grid on
```

默认自动归档的 rt_run_*.mat 保存会话 Trace、FinalWire 和 FinalState。需要留存全部曲线时另行执行 `save(fullfile(CL_RT_PkgRoot,'runs','curves.mat'),'out','-v7.3')`。自动套件的短测和脉冲还会写出 short-monitors.mat 和 pulse-monitors.mat。

#### 遥控输入

将 ControlSource 设为 `'rc_joystick'`，运行 initHIL 即可打开同一机数的 `_RC` 模型。真实遥控器每 20 ms 采样，按 2 ms 保持。无摇杆时可用 `python scripts/run.py rc-check --plant flexible` 验证合成输入。测试不改已构建文件。

### 柔性模型回归

本节为历史回归流程，所需验证源码和专用回放模块见[独立回归](#独立回归)。

```powershell
python scripts/run.py all --plant flexible
python scripts/run.py short --plant flexible
```

#### 机数与结果文件

柔性对象按[主代码机数](../../src/config/aircraft_config.h)加载下表中的构型。其他机数的可用对象见[机数表](#切换对象和机数)。

|机数|脚本顶层|状态长度|观测 / PWM|报告|
|---|---|---|---|---|
|3|build/models/n3/CoFly_flexible_3_RT.slx|552|21 / 15|flexible.json|
|5|build/models/n5/CoFly_flexible_5_RT.slx|912|35 / 25|fleet.json|

五机读取 `plants/flexible/data/case5.bin`，线上依次为 A、B、C、D、E，沿翼展从左到右为 D、B、A、C、E。通信每拍 14 轮。五机 suite 依次做 5 秒配平、故障、带短脉冲的重启。检查 `short.completed` 与 `short.plant` 均为 2500，`short.aborted` 为 31，`short.lastMax` 与 `short.wireMax` 小于 1e-8。第 4 拍缺 E 确认时，前四板计数 5，E 为 4，动力学仅推进 4 次。

#### 默认三机结果

打开命令输出的 runs/时间-flexible-short/flexible.json。short.completed 和 short.plant 应为 2500，short.lastMax 是 C++ 回放最终状态和导数的最大绝对差，short.wireMax 是每个时刻全部 21 个观测的最大绝对差。short.offlineMax 对比原 S-Function 脱离网络后的重放。三项都须小于 1e-8。三机模型保留九轮协议。通信 MEX 第七输出的布尔提交脉冲接到 flexible 的第二输入。flexible 不使用多体对象的 16 维监视量、铰链量或制导占位。验证套件由脚本在独立 MATLAB 进程中执行。

suite 依次跑 5 s、65 s、1 s 重启、2 s 限速、40 ms 小扰动、故障和 40 ms 复位。flexible 回环的配平模式按构型计算第四路油门 PWM，取最近的整数微秒（三机和五机均为 1532 μs）。其余四路均为 1500 μs。77778 和 77777 的前四拍分别给 A 的左副翼、B 的右副翼、C 的升降舵增加 2 μs，三机油门增加 1 μs。检查 pulse.mat 中 obs 随时间的变化，和 reset.mat 的初值做比较。77777 第 4 拍扣住 C 的 COMMITTED 回复，mock 的 A/B 计数各 5，C 为 4，主机只能积分 4 次。LastPreparedWire 是失败拍发送前的观测。正常会话中它对应最后一次准备的拍首，不能当作最后一步结束后的值。multibody 使用 preset 模式。

### 从只读来源重建数值表

重建基准需要 `verification/` 中的导出与对照程序及原始输入。依赖 MATLAB R2025b、Simulink、航空航天函数（atmosisa、dcm2angle）、本地 MinGW、Python 3.13 与 NumPy。将 `$tony` 设为只读的 Tony 源目录。下例使用开发机路径。

```powershell
$tony = Join-Path $HOME 'OneDrive/Studies/Papers/doctoral thesis/Scripts/Chapter5 Control/material/TonyAircraftReality'
python scripts/isolate.py "$tony"
python scripts/run.py reference
$ref = (Get-ChildItem runs/*-reference -Directory | Sort-Object Name -Descending | Select-Object -First 1).FullName
python verification/tony.py "$ref"
python scripts/run.py build
python scripts/run.py verify --reference "$ref"
python scripts/isolate.py "$tony"
```

确认 reference 命令退出成功并核对打印目录，避免并行重建时选错。本次的 [196 个 SHA-256 摘要](#输入文件校验清单) 包含 18 个输入和 178 个压缩包成员。isolate 只读原件，首轮用独立字节流复制受检文件，随后按 SHA-256、大小与源 mtime_ns 比对，复核压缩包每个成员。runs/tony_inputs 的源文件及库副本不作开发修改。若版本变化，先核对输入版本，不覆盖已有基准。reference 从隔离目录启动，只执行验证脚本和副本，生成 init3/5.mat、case3/5.bin、projection3/5.bin、wind.bin 和 ref{3,5}_{2,5}.bin。常规运行仅需要 plants/flexible/data 的两个 case，验证程序会将其与本次导出逐字节比较。若在新副本中重建缺失的表，在 reference 完成后、运行 verification/tony.py 前使用下列命令，仅补缺失文件。

```powershell
foreach ($n in 3,5) {
    $target = "plants/flexible/data/case$n.bin"
    if (-not (Test-Path -LiteralPath $target)) {
        Copy-Item -LiteralPath (Join-Path $ref "case$n.bin") -Destination $target
    }
}
```

MATLAB 仍负责原始 CSV 解析、机翼片条系数选择、尾翼系数、海平面密度、螺旋桨包线和风网格导出，提供同起点比较用的原始配平快照。历史基准使用原始刚度，三机 case 的 SHA-256 为 `2c331137bea2ec033c25fcf0702882327e917671aebd4604542bf5e8563f63e6`，五机为 `00fbd81d80663269526c53003f3c05a24058b6550ab1287398eb2e3bed768632`。当前构型见[主翼实测刚度](#主翼实测刚度)。原始工况文件是 cases 下的主翼片条气动系数、正文尾翼系数和动态工况统计三个 CSV。用 Initialization/wind_grid.mat 的两个轴和全量风值做对照，不将大网格作为日常静风回环依赖。七机入口 TonyAircraft7(4,5) 在 reference 中专门检查缺片条错误，缺 28 片时拒绝运行。五机支持离线和锁步回环。运行时无 MATLAB 动力学回调。

数值文件均为小端 float64、MATLAB 列主序。case 的前十项依次为机数、节点数、梁数、密度、ρ、容差、迭代上限、配平推力 N、配平舵角 rad、10 m/s 推力上限 N。随后是节点坐标 m、局部矩阵、集中质量 kg、各梁的端点、长度、片条参数与节点号、端点变换、截面 M/C/D 以及初态和初始导数。精确顺序见 verification/tonyReference.m 的 put 和 cases/TonyAircraft.cpp 的 read。没有任何时间轨迹写入 case。

### 动力学源码对照

下表右列相对 plants/flexible。每个实例持有自己的 Stepper、方程和工作区。固定工况下把 MATLAB 通过 DataFlow 与 EquationTerms 传递的动态字段改为显式组合和定长局部量。节点和梁循环合并同一位置的项，避免重复遍历和临时高阶张量。

|MATLAB 路径、类或方法|落点和作用|
|---|---|
|run_TonyAircraft、Initialization/InitTony3、InitTony5|verification/tonyInit.m 只取 control init 之前的物理部分。三机和五机分别构造，原入口默认五机|
|cases/TonyAircraft3、TonyAircraft5 → TonyAircraft、SECTION|cases/TonyAircraft.cpp、Geometry.cpp 的 geometry 独立生成 1.5 m 机翼、水平尾翼、垂尾、机身、局部坐标与截面，检查输入几何和材料|
|FiniteElement/SimpleFEM|FiniteElement/SimpleFEM.cpp 的 simpleFEM，节点质量、拓扑、中心根节点和消元顺序|
|Projection → TonyFastProjection、TonySparseTensor3.tensorprod|FiniteElement/Projection.h 和 Equation::edge、node。两组 phi 均为单位阵，材料阻尼为零，A12、GAMMA4 为零。verification/projection.h 逐项对照 A、LAMBDA 与 GAMMA1…4 沿第 2/3 轴的 sin(1:n) 收缩|
|Trim_Flight_Mode_Lnm.CalculateOrder、StrainTvr、calc_delta_Tr、NewtonRaphsonIterator|Initialization/Trim_Flight_Mode_Lnm.cpp 的 Trim::recover、balance、solve。只实现 10 m/s、水平直线、零航向配平。用树上应变恢复消去节点位姿，保留速度、内力、根滚俯、公共舵角、左右差动和推力。中心速度模、垂速、三轴角速度组成五个约束。冷启动中心差分雅可比，带主元 LU，使用未除质量的等价平衡式|
|All_Euler_Lnm.Calculate、Intrinsic_Lnm|Formula/All_Euler_Lnm.cpp 的 Equation::calculate、node、edge。速度惯性项、梁内力和柔度耦合、残差及解析雅可比|
|AttitudePosition、global_velocity、Lgb、Cross_Product|Function/Math.h 和 Equation::node 恢复 ZYX 运动学，姿态变化对重力和位置的导数使用欧拉角速率到机体系角速度的解析变换|
|FollowerForce、StaticForce、Engine|Equation::calculate、node 的 loads，随动力在节点局部系，静力从 NED 转回局部系，推力沿节点局部第二轴正向|
|WindInput、Wind、AeroPatilNode|Terms/WindInput.h 的 at、apply 和 Terms/AeroPatilNode.cpp 的 Strip。先减阵风，基本气动用两端平均，舵面增量用指定节点。保留库中雅可比计算时再次平移速度评估点的语义|
|TonyRealStep → GeneralizedAlphaIterator|Iterator/GeneralizedAlphaIterator.cpp 的 Stepper::step 和 Solver/BlockLU.cpp 的 Blocks::solve。迭代失败不提交，不复用旧数值分解|
|执行机构响应和观测|[Actuator.h](plants/flexible/Actuator.h) 的 Loop::advance、observe，[ThrottleActuator.h](plants/flexible/ThrottleActuator.h) 的单机推力动态，Equation::observe，mex/flexible_mex.cpp 和 simulink/flexible_sfun.cpp|

排除 TonyFlight 中指令、FCS、制导、PID、跟踪微分器、滑模、控制增益、控制分配、主动减载、舵面补偿及线性化替代求解。推力上限采用 Tony 的台架计算结果，油门方向和执行机构动态按 CoFly 配置。未用压力比例再次缩放舵面偏差。没有运行含控制器的 TonyFlight 闭环。

### 状态与因果关系

|物理量|三机 / 五机|含义|
|---|---|---|
|q1|186 / 306|每节点三线速 m/s、三角速 rad/s|
|q2|180 / 300|每梁三内力 N、三内力矩 N·m|
|attitude、r|各 93 / 153|每节点滚转、俯仰、航向 rad，北、东、地向下位置 m|
|x、dx|各 552 / 912|外部依次排列上述四段，dx 同序、单位再除秒。内部只将同节点姿态和位置并排，pack/unpack 双向转换|
|物理输入|9 / 15 舵角，3 / 5 推力，三组 6×节点数|依次为绝对舵角 rad、推力 N、随动力、静力、阵风。重力 9.8 m/s² 已含在静力第三行。风场测试给局部第三分量加风速和 0.01 m/s|

直通数值接口 `[obs,xd,ms]=flexible_mex(file,U,h)` 用 double 输入，每列按表中物理输入顺序展平，处于执行机构之后。每列输出对应一次步末，观测每节点 7 项使用 rad、rad/s、m/s。输入矩阵行数为 4×机数+18×节点数。

回放 SIL 或 bench 时，将 `out.surfaceInputLog.Data(1:CoFlyLockstepTrace.Completed,:).'` 作为 double 输入传给 `[wire,last,ms]=flexible_mex(file,inputs)`，行数为 4×机数。uint16 的 5×机数行 PWM 接口只适用 mock 的固定标定。回放返回含初始拍的 (7×机数)×(N+1) 观测及最终 [x;dx]。S-Function 只在 mdlUpdate 收到提交脉冲时推进，mdlOutputs 读当前值。相同 tick 重入无效，跨拍报错。

三机从左到右对应 B、A、C，结构坐标横向位置分别是 −1.5、0、1.5 m。MATLAB 节点 3、7、11 对应 C++ 索引 2、6、10。线上按 A、B、C 取 7、3、11。结构坐标右、前、上到机体系前、右、下的映射为 (y,x,−z)。逐机输出姿态 deg、机体系角速率 deg/s、扣除同节点风速后的速度模 m/s。三机总计 21 项，五机为 35 项。

[舵面模型](#舵面角度与-pwm) 输出相对中立的目标偏转量。经过[舵机动态](#舵机动态)后，multibody 用实际偏转量计算气动力。flexible 将每机舵角重排为左副翼、升降舵、右副翼，叠加[公共配平角](#主翼实测刚度)得到气动模型所需的绝对角。因此中立指令对应零偏转，三机 flexible 的初始绝对舵角约为 2.482°。

multibody 直接使用归一化油门。flexible 按单向油门计算每台发动机的目标推力 `T = clamp(u, 0, 1) × Tmax`。`u` 是经过本机 PWM 标定还原的油门指令。低杆对应零推力，半油门对应约 2.585 N，满油门对应约 5.169 N。三机的配平推力约 0.33258 N，对应约 6.434% 油门。配平值只用于初始化。

`Tmax` 取自 `TonyAircraftReality/cases/TonyAircraft.m` 的 DFP1070 台架模型。该模型在 10 m/s 下对 10、11、12 V 三组转速分别插值，按 `T = ρ n² D⁴ Ct(J)` 计算推力，并将最小值 5.169316040444655 N 存入三机和五机构型文件。运行时使用这个固定上限。台架数据覆盖满油门，中间油门采用线性映射。直通物理输入接口依然接收牛顿值，不重复施加油门动态。

### 怎样判断一致

广义 α 参数 ρ=0.3，αf=1/(1+ρ)，αm=(3−ρ)/(2+2ρ)，γ=0.5+αm−αf。每步预测 x+h·dx，在加权状态求残差和新雅可比，修正量二范数小于 1e-9 时接受当前候选，最多 100 次。每次解非对称系统，先消位姿再从叶节点向内消速度和关联梁。每个 6×6 块部分选主元，极小主元或非有限量报错。投影只保留节点与相邻梁的非零块，未降阶。每次初始化可用 Trim::solve 冷求配平，轨迹比较及回环使用已经核对过的相同数值快照。

每组从配平开始，依次静风、第一舵面 ±0.001 rad、末机 +0.02 N、非对称随动与静载、风网格，共六条 40 ms 轨迹。风按每步起点的位置做双线性插值，越界时沿最外侧网格线性外推。输入零阶保持，末端核对状态、导数、载荷、观测、残差，最后一拍核对完整 J 和 D。参考文件只向 C++ 提供输入，输出比较在 Python 独立完成。查看 runs/*-native/errors.json 的 test、time_ms 和 component，分量以 1 起算，矩阵为行列。按 verification/tolerance.json 固定绝对与相对容差之和判定，报告相对误差使用 1e-9 分母下限。近零项的相对数需结合绝对量看。两个采样周期之间仅在 10、20、30、40 ms 对齐，差异单列。

详细误差和耗时见[数值验收](#数值验收)。通信与板端验收见[实施记录](#实施记录)。

## 验收总表

| 2026-12-16 的检查 | 结果 | 记录，位于 `runs/` |
|---|---|---|
| 移除专用回放模块前的构建 | 未包含 `verification/`，编译 8 个 MEX，生成三机 5 个模型和四机 3 个模型。三机自动回环完成多体 5000 步、柔性 1000 步。 | `20261216-153531-noverification` |
| 有线实板 | 三块板的路由、ARP 和本地 UDP 绑定通过。三机 HELLO 返回 `Contract=2`，未进入动力学，实板闭环待复测。 | `20261216-150701-bench-wired`、`20261216-151055-wired-hello.json` |
| 固件版本兼容 | 主机接收端 28 例通过。三个模拟节点分别报告不同固件版本，回环完成 2500 步，三板均确认退出。 | `20261216-151643-mixed-firmware`、`20261216-151643-mixed-mock` |

以下结果来自无板回环、离线数值对照和本机构建。

### 2026-12-16 主机构建与初始化

使用 [buildHIL](buildHIL.m) 编译主机和生成模型，[initHIL](initHIL.m) 负责仿真参数和打开模型。下表目录位于 `runs/`，省略 `20261216-` 前缀。早期记录中的 Tony 对应当前的 `flexible`，旧构建目录和固件环境名称仅用于追溯。

|检查|结果|记录|
|---|---|---|
|历史一键构建|当时包含两个专用回放模块，共 8 个 MEX。三机两类对象的脚本和遥控模型、摇杆标定模型均通过检查|110831-build|
|按机数生成|1、3、4、5、7 机共 19 份模型通过编译和代数环检查，柔性对象只在 3、5 机生成|110447-models、110831-build、110328-models、111205-models、110619-models|
|机数约束|Python 和 MATLAB 各通过 18 种组合检查，拒绝无可用数据的构型|111319-counts|
|无历史文件运行|本机独立源码副本从空目录重建。默认 multibody 5000 步，flexible 1000 步。三板全部确认退出|111203-clean|
|柔性数值|三机与五机，2 ms 与 5 ms，MEX 和独立 C++ 各 336 步通过数值基准|111329-verify、111557-native|
|连续启动|三机、五机的两类对象及四机多体，各连续启动 250 和 20 步。会话、板数、提交数及模型文件时间检查通过|110426-smoke、111539-smoke、110631-smoke|
|三机 multibody|10/10，65 秒完成 32500 步。5 秒回放最大状态差 1.42e-14，离线观测差 0。断包仅推进 4 步|111646-suite|
|三机 flexible|7/7，65 秒完成 32500 步。回放终态和短测离线观测最大差均为 0。断包后推进 4 步，复位会话 20 步通过|111926-flexible-suite|

### 2026-12-16 通用 HIL

主代码宏保持 3。平台编译见 `20261216-103053-pio`。通用 `teensy41_hil` 在五种构型全部构建成功，另验证正常、普通调试、HIL 三个构建环境。前一版 HIL 调试环境已移除。机数读取及非法构型测试见 `20261216-104928-counts`，地面站内存串口测试见 `20261216-104611-station`。

下表为新增构型的独立运行结果。每组完成 2500 次提交和推进，末板缺确认时均停在第 4 拍，新会话复位后完成 20 拍。各组 C++ 回放终态最大差均为 0。时间取自启用抓包的 5 s 开环仿真，详见本机 runs 对应目录的 fleet.json、mock_loopback.json 和 matlab.log。

|构型|每拍轮数|退出掩码|墙钟 s|均值 ms|P95 ms|最大 ms|超过 2 ms|目录|
|---|---|---|---|---|---|---|---|---|
|多刚体 1 机|3|1|0.538|0.215|0.273|12.270|0.04%|20261216-104524-multibody-1-suite|
|多刚体 4 机|14|15|3.210|1.284|1.574|12.585|0.76%|20261216-104338-multibody-4-suite|
|多刚体 5 机|14|31|4.044|1.617|2.001|14.180|5.04%|20261216-104719-multibody-5-suite|
|多刚体 7 机|19|127|6.020|2.407|2.926|13.220|100.00%|20261216-104615-multibody-7-suite|
|Tony 5 机|14|31|4.279|1.711|2.096|13.357|8.72%|20261216-104431-tony-5-suite|

七机整拍平均约 415 Hz，UDP 事务均值 2.154 ms，提交后推进和调度均值 0.253 ms，未达到 500 Hz。所有构型都保持 2 ms 逻辑时间。多体非三机沿用同侧机体和铰链参数，尚未分别标定。模拟板按预设给 PWM，无实机控制律或硬实时结论。

Tony 原数值基准为 20261215-214618-reference。本轮重新编译后的 20261216-104651-native 与 20261216-104947-verify 分别通过 3、5 机 × 2、5 ms 的全部 336 步对照，未改变容差。原生测试覆盖 15、25 路 PWM 的正负扰动、机号顺序及执行机构延迟。

默认三机复验见 20261216-104922-suite（原 10 项）和 20261216-105222-tony-suite（7 个会话）。65 s 对应墙钟分别为 33.912 s 和 45.546 s。20261216-105448-audit 复核五组新增构型共 55,000 份状态报文与各层上下行校验值，重建同名模型通过。多体观测与求解器速度映射和旋转矩阵交叉核对的最大绝对差为 1.421e-14。

<details>
<summary>历史基线、固定模型复验和性能数据</summary>

### 2026-12-15 历史基线

2026-12-15，CoFly 主工作树 HITL，起点 3b38f89。测试限于同一台 Windows 电脑，PC 127.0.0.1:24550，三板模拟分别为 127.0.0.2、.3、.4 的 UDP 24551。原始记录在本机 runs，下面的目录名均相对此处。复现见 [README](#首次构建)。

|项目|结果|证据及限制|
|---|---|---|
|原 10 项|10/10 通过|20261215-220257-suite/rt_verification_summary.json。MEX 路径、离线 401 样本、5 s 阶跃、65 s、连续会话、1 倍限速、制导占位、断包、250 拍字节一致、遥控映射。另检 A 板 CH1 为 0 → 0.0625|
|去参数 fp 和协议约束|PC 23/23，飞控与 Python 17/17|verification/native.py。HELLO_ACK +16 保留位填零、任意值重算 CRC 可接收。板号、Schema、CRC、PWM、就绪等负例仍拒绝。UART、PREPARE、虚拟许可单独断言|
|普通与调试固件|2/2 编译通过|20261215-220001-pio，teensy41 和 teensy41_debug 的 .symbols 均为 0，默认环境不变|
|HITL 与调试固件|2/2 编译通过|同目录 teensy41_hil3 和 teensy41_hil3_debug 分别 59、66 个相关符号。调试 RAM1 余 35552 B|
|地面站|2/2 窗口通过|20261215-220003-station/passed.txt。原窗口与 --hitl 的 Tk 控件实测，串口传输、分包、重连、识别与权限使用内存模拟|
|Tony 物理等价|四组通过|20261215-214618-reference、20261215-215041-native、20261215-215027-verify 和重新构建后的 20261215-220737-verify。三机与五机、2 ms 与 5 ms 共 336 步，双精度，见[逐量误差](#数值验收)|
|Tony 接口|15 路正负扰动通过|verification/channelTest.h 校验三机顺序、独立舵面、方向舵忽略、重复拍、执行机构延迟、相对风速及角速度符号|
|8DOF 回环|5 s 与 65 s 通过|20261215-220144-short、20261215-220257-suite，原始输入重放 2500 步、故障末状态和退出掩码均通过|
|Tony 回环|7/7 通过|20261215-220542-tony-short、20261215-220625-tony-suite，含 65 s 配平、小扰动、故障后复位及会话更换|
|源目录和依赖|18/18 文件，178/178 成员复核通过|tony_inputs/manifest.json、library.json、[摘要](#输入文件校验清单)。验证脚本在副本外，运行不读原址|
|板端控制与实物|未运行|真实会话协议、时钟和虚拟输出适配在 PC 执行。控制后端为替身，实际控制律只编译。未接板、未枚举或打开真实串口、未烧录、未输出到执行机构|

### 2026-12-16 固定模型复验（历史版本）

该版本直接加载 host/models 的 SLX，现行方式见 [flexible 运行与读图](#在-simulink-中运行)。下文原始性能表保留 12 月 15 日的测量口径和数据。以下目录相对 tools/teensy_hitl/runs。

|复验内容|结果|证据|
|---|---|---|
|生成并重新载入|两份 Tony 模型编译通过，代数环 0，每份 8 个示波器、4 个数显、8 个逐拍记录|20261216-094838-tony-models/matlab.log 和两份 PNG|
|统一入口|在独立 MATLAB 桌面检查 5/5 种选择，顶层 Open=on。打开 Tony 脚本后 2500/2500 拍，自动归档通过|20261216-095939-entry-ui/matlab.log、tony.json|
|Tony 脚本|7/7，5 s 与 65 s 分别为 2500、32500 拍。全部有效终态与 C++ 回放一致，5 s 离线 Simulink 观测最大差 0|20261216-094930-tony-suite/tony.json|
|Tony 异常|会话 77777 缺 C 回复时只推进 4 步，终止确认掩码 7，重启复位通过|同目录 mock_loopback.json、fault.mat、reset.mat|
|Tony 遥控|300/300 拍，合成六轴输入的八通道最大误差 0，模拟 A 板收到第 0、249 拍不同指令。真实设备未运行|20261216-095557-tony-rc/tony.json 和 mock_loopback.json|
|兼容性|多体 10/10。PC 接收端 23/23、C++ 与 Python 互读 17/17|20261216-095055-suite/rt_verification_summary.json、verification/native.py|

|Tony 的实测范围|均值 ms|中位|P95|P99|最大|超 2 ms 拍数|重传 / 失败|
|---|---:|---:|---:|---:|---:|---:|---|
|5 s 输入纯 C++|0.11845|0.1130|0.14385|0.1943|0.2706|0 / 2500|无网络 / 0|
|5 s 离线 Simulink|0.14016|0.1305|0.1723|0.24485|6.4865|1 / 2500|无网络 / 0|
|5 s 回环|1.01297|0.9681|1.3180|1.51395|10.6382|1 / 2500|0 / 0|
|65 s 回环|0.95056|0.8948|1.1943|1.36905|13.2806|10 / 32500|0 / 0|
|2 s 限速|1.99846|1.9982|2.02695|2.05045|3.1998|293 / 1000|0 / 0|

5 s、65 s 和限速 2 s 的净墙钟分别为 2.5332、30.9027、1.9988 s，对应 1.974、2.103、1.001 倍。65 s 的通信平均 0.792 ms，提交后推进及调度平均 0.159 ms。限速统计计入主动等待。以上脚本测试未展开模型窗口，测到的平均吞吐不能保证每拍满足 2 ms 截止时间。

另在桌面打开 Tony 脚本窗口运行 5 s，实测墙钟 3.921 s，15 拍超过 2 ms，最大 188.952 ms。该结果与上表不展开窗口的回归分开记录。

RC 测试保持 1 倍限速。独立批处理在请求打开窗口时，20261216-095247-tony-rc 的 0.6 s 用了 1.081 s，最长一拍为 422.81 ms，通信最大 1.61 ms。对照测试只加载模型，20261216-095557-tony-rc 用了 0.599 s，最长一拍为 11.20 ms。两次八通道最大差均为 0。自动回归采用后者，日常 initHIL 仍打开模型窗口。该对照不能确定操作系统和绘图各自引入的延迟。

### 2026-12-15 同一次输入下的耗时

AMD Ryzen 5 5600，MATLAB R2025b Update 5、MinGW 8.1.0，MEX 优化构建，Tony 核心 C++17 -O3、Eigen 单线程，原对象按 buildHost 的 -O 编译。以下取两套完整验收中各自的 5 s 输入，均为 2500 拍，无限速，包含首拍。每套之前经过独立 5 s 短测，完整套件重启服务和 MATLAB。单位 ms。各模型的输入各自保持一致，8DOF 是原 PWM 序列，Tony 是配平。数值压力测试另列于[单线程性能](#数值验收)。

|对象|范围|均值|中位|P95|P99|最大|超过 2 ms %|重传 / 失败|
|---|---|---:|---:|---:|---:|---:|---:|---|
|8DOF|纯 C++|0.034263|0.0332|0.0415|0.0506|0.1071|0|无网络 / 0|
|8DOF|离线 Simulink|0.10264|0.0923|0.1588|0.2138|1.6658|0|无网络 / 0|
|8DOF|完整回环|1.2183|1.1684|1.6811|1.8988|9.5583|0.68|0 / 0|
|Tony|纯 C++|0.11811|0.113|0.14335|0.1862|0.2528|0|无网络 / 0|
|Tony|离线 Simulink|0.12129|0.115|0.1438|0.18245|4.7918|0.04|无网络 / 0|
|Tony|完整回环|0.91495|0.8719|1.0896|1.2555|13.315|0.04|0 / 0|

纯 C++ 在批量 MEX 内对每次动力学推进计时，不含 MATLAB 数据传递。8DOF 在 verification/multibody_replay.cpp 逐级求气动力、推力和原 mb::rhs 的四阶积分，所有状态与原模型最大绝对差 1.42×10⁻¹⁴。Tony 用同一 Loop::advance，回放最终 552 维状态及导数最大差为零。离线 Simulink 将内存模型的 UDP 子系统替换为 playback_sfun，包含求解器、日志和调度，不开网络。两模型离线 21 维观测和对应回环均逐值相同。完整回环从拍首至下一逻辑边界计时，含三板服务和 Windows 调度。数据见 aircraft3.json、performance.json 与 tony.json。

### 长跑和节拍

墙钟为第一次 TickAt 到最后一次 ClosedLoopMs 结束，排除启动、编译和配平。不限速短测也使用同一口径。限速行超过 2 ms 的统计包含主动等待。

|对象|模式|仿真 s|墙钟 s|倍率|均值 ms|中位|P95|P99|最大|超 2 ms 拍数 / 总数|重传 / 失败|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
|8DOF|不限速|5|3.0467|1.6411|1.2183|1.1684|1.6811|1.8988|9.5583|17 / 2500|0 / 0|
|8DOF|不限速|65|31.6649|2.0527|0.974|0.918|1.2629|1.5011|6.6653|12 / 32500|0 / 0|
|8DOF|1 倍限速|2|1.9974|1.0013|1.997|1.9986|2.0143|2.0265|2.6739|228 / 1000|0 / 0|
|Tony|不限速|5|2.2880|2.1853|0.91495|0.8719|1.0896|1.2555|13.315|1 / 2500|0 / 0|
|Tony|不限速|65|29.7466|2.1851|0.91502|0.8767|1.0852|1.2637|14.338|6 / 32500|0 / 0|
|Tony|1 倍限速|2|1.9987|1.0007|1.9984|1.9986|2.0112|2.0186|3.8579|284 / 1000|0 / 0|

65 s 两组都完成 32,500 拍。九轮协议及模拟服务平均占用约 0.833 和 0.781 ms，提交后至下一边界均值约 0.141 和 0.134 ms。平均吞吐约 1026 和 1093 拍/秒，仍有超过截止时间的拍，无法保证 500 Hz 硬实时。多次运行的最大耗时也会变动，例如独立 8DOF 短测曾达到 34.10 ms。保留 2 ms 逻辑时间，不补拍、不跳步。

故障另计，两对象各一次预期终止。会话 77777 在 step 4 的第一次和两次重试均缺 C 回复，缺失掩码 4，三个 ABORTED 齐全使 Aborted=7，Completed、PlantSteps、FailingStep 均为 4。PhaseAttempts 只统计已完成拍，故障尝试数查 mock_loopback.json 的 withheld_commit_replies。A/B 记录 5、C 记录 4。用前四次实际提交的 PWM 重放，8DOF 末次观测最大差 6.66×10⁻¹⁶，Tony 为零。故障后重新开始的 8DOF 原始帧测试和 Tony 配平复位均通过。

### 适用范围

Python 返回确定性虚拟 PWM，无控制反馈。未验证真实控制算法的闭环稳定性、板间链路时序、真实 USB、SD 持久化、按键、传感器或实体 PWM。Tony 负推力和油门增益只用于仿真，方向舵未建模。该历史版本的五机仅测了离线，当前五机回环见上表。七机仍缺片条数据。原始片条、风网格、包线和对照用初值由 MATLAB 预处理，参见 [Tony 教程](#柔性模型) 与[迁移对照](#迁移对照)。

</details>

## 数值验收

<details>
<summary>展开 flexible 的误差、步长对比与单线程性能</summary>

2026-12-15。基准来自 runs/20261215-214618-reference。独立程序本次输出为 runs/20261215-215041-native/errors.json、ref*.log 和 ref*.bin.csv。MEX 另见 runs/20261215-215027-verify/matlab.log。复跑方法见 [flexible 教程](#柔性模型)。

### 同步长比较

336 个步末、24 对完整雅可比、4 个复位检查均通过。按 5 ms 和 2 ms 两个独立参考分别判断。表中绝对和相对最大值分别统计，位置对应最大绝对值。RMS 为所有标量误差的均方根。分量从 1 起，矩阵报 [行,列]，混合量按原 SI 数值分量统计。工况 1 至 6 是静风、正舵、负舵、推力、非对称载荷和风场。J 对状态求导，D 对状态导数求导。

|机数|步长 ms|量|最大绝对差|最大相对差|RMS|工况|时刻 ms|分量|不合格数|
|---|---|---|---:|---:|---:|---:|---:|---|---:|
|3|5|x|1.24e-13|1.97e-06|4.81e-15|3|20|343|0|
|3|5|dx|6.56e-11|0.000156|2.35e-12|3|25|343|0|
|3|5|balance|2.18e-13|2.66e-05|5.88e-15|5|15|38|0|
|3|5|loads|1.78e-15|4.56e-08|6.12e-17|2|40|39|0|
|3|5|sensor|3.1e-14|1.97e-06|1.63e-15|5|25|6|0|
|3|5|J|3.07e-14|4.95e-06|7.91e-17|3|40|[403, 404]|0|
|3|5|D|5.55e-17|1.16e-16|3.02e-19|1|40|[13, 13]|0|
|3|2|x|3.07e-13|1.82e-05|1.19e-14|3|24|331|0|
|3|2|dx|5.32e-10|0.00042|1.59e-11|3|26|331|0|
|3|2|balance|7.79e-13|8.04e-05|1.7e-14|3|14|14|0|
|3|2|loads|5.33e-15|7.07e-08|9.51e-17|2|38|39|0|
|3|2|sensor|6.14e-14|1.82e-05|3.09e-15|2|20|6|0|
|3|2|J|5.05e-14|4.95e-06|1.45e-16|3|40|[376, 377]|0|
|3|2|D|5.55e-17|1.16e-16|3.02e-19|1|40|[13, 13]|0|
|5|5|x|2.13e-13|3.16e-06|5.35e-15|4|25|559|0|
|5|5|dx|1.24e-10|0.00169|2.74e-12|4|30|559|0|
|5|5|balance|2.26e-13|0.000214|6.1e-15|6|25|38|0|
|5|5|loads|3.11e-15|1.79e-07|6.94e-17|5|40|87|0|
|5|5|sensor|2.42e-14|3.16e-06|1.57e-15|4|20|55|0|
|5|5|J|2.4e-14|4.1e-06|6.04e-17|2|40|[667, 668]|0|
|5|5|D|5.55e-17|1.16e-16|2.36e-19|1|40|[13, 13]|0|
|5|2|x|5.51e-13|1.73e-05|1.22e-14|4|30|559|0|
|5|2|dx|8.46e-10|0.0252|1.68e-11|4|32|559|0|
|5|2|balance|8.79e-13|0.000267|1.63e-14|4|36|38|0|
|5|2|loads|4.44e-15|2.66e-07|8.73e-17|3|38|63|0|
|5|2|sensor|7.48e-14|1.73e-05|2.87e-15|4|40|27|0|
|5|2|J|7.41e-14|4.72e-06|1.39e-16|4|40|[616, 617]|0|
|5|2|D|5.55e-17|1.16e-16|2.36e-19|1|40|[13, 13]|0|

### 不同步长之间

只看 MATLAB 的两组独立轨迹。在 10、20、30、40 ms 的共同端点，三机状态最大差 0.10054，导数最大差 32.55981，五机状态最大差 0.10978，导数最大差 219.58205。这里跨越速度、内力、力矩、角度、位置等不同量纲，数字用于发现步长敏感性，不能解释成统一的角度或速度偏差。风场按各自步长在当前位置重采样。上述差异不进入同算法同步长的移植误差。2 ms 参考只能支持实现一致性，未做连续真解或实飞精度验证。

### 单线程性能

本机 AMD Ryzen 5 5600，Windows x64。Python 3.13.5、NumPy 2.4.6，独立程序选用 R2026a 支持包的 MinGW g++ 14.2.0，-std=c++17 -O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE，静态链接，Eigen 单线程。MATLAB R2025b Update 5 选择的是另一套 MinGW 8.1.0。每组独立程序先预热 50 步，再测 1000 步，首舵 +0.001 rad，每 20 步复位，计时不含复位。单步含全部非线性迭代，组装和线性求解列给均值。所有时间单位 ms。

|机数|步长|均值|中位|P95|P99|最大|超 2 ms %|组装|线性求解|最大迭代数|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|3|5|0.29179|0.2865|0.33775|0.44381|0.5808|0|0.14172|0.14798|3|
|3|2|0.20953|0.1904|0.29931|0.3264|0.4759|0|0.10126|0.10692|3|
|5|5|0.48285|0.4774|0.60206|0.70269|0.8057|0|0.23396|0.2456|3|
|5|2|0.36886|0.32705|0.50682|0.61421|1.0276|0|0.17887|0.18762|3|

取本次两份 2 ms 日志各一次初始化，包含读表、几何、矩阵、两个独立实例和输入构造。三机 0.631 ms、五机 1.338 ms。另计从零内力求配平的时间分别为 168.70、712.65 ms。最耗时的两个部分是方程组装与线性求解，简单配平不代表多次 Newton 迭代的成本。

#### 分解策略

同一个首拍非对称矩阵，稠密部分选主元 LU、Eigen SparseLU 和块消元都在每次重新数值分解。稀疏方法在计时前建立符号分析。3 次预热，25 次取中位，线性残差必须小于 1e-10。分块时间包含转出外部次序。无显式求逆，未以对称正定处理耦合矩阵。

|构型|阶数|标量非零|储存 6×6 块 / 全部块|稠密 ms|稀疏 ms|分块 ms|
|---|---:|---:|---:|---:|---:|---:|
|三机|552|6305|334 / 8464|6.7176|0.4290|0.0498|
|五机|912|10478|554 / 23104|26.7139|0.8771|0.0830|

专项测试拒绝奇异块、零迭代预算和错误状态推进。实际轨迹的线性残差用 ‖Aδ+F‖ / max(1,‖F‖) 检查。完整物理项的比较保留在每次构建目录。首轮雅可比失败样例和纠正过程见[实施记录](#实施记录)。500 Hz 调度还需计入模拟服务、UDP 和 Simulink，见[验收总表](#验收总表)。

</details>

## 迁移对照

<details>
<summary>展开飞控、地面站和协议的逐文件迁移说明</summary>

以 git show 528c840b04296e903bf9f42cbf5d01fbae19a33c 的文件为三方比较基线（Scale PID actuator allocations before mixing）。git diff 528c840b HEAD 显示控制、混控、标定和 SD 服务均已有演进。通过 git archive 读取历史文本并按行比较，忽略换行符。交付包未改其控制器，这与候选基线一致。保留当前全部控制与分配实现。

|路径|交付相对基线|HEAD 相对基线|处理与理由|
|---|---|---|---|
|src/actuators/actuator_output.cpp|变动|同基线|提取共用限幅和命令打包状态，虚拟侧不写 Servo|
|src/actuators/actuator_output.h|变动|同基线|提取共用限幅和命令打包状态，虚拟侧不写 Servo|
|src/allocation/master_mixer.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/allocation/slave_mixer.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/command_generation.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/configuration_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/configuration_controller.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/control_modes.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/control_modes.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/control_types.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/master_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/pitch_indi_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/pitch_indi_controller.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/pitch_pid_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/roll_damping_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/roll_pid_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/slave_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/control/yaw_rate_pid_controller.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/diagnostics/debug_print.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/ground_station_service/ground_station_service.cpp|变动|演进|保留普通校准，HIL 不链接校准和重启路径|
|src/ground_station_service/ground_station_service.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/interaircraft_comm/interaircraft_comm.cpp|变动|同基线|保留线上结构，增加按阶段收发许可与帧校验|
|src/interface/human_interface.cpp|变动|演进|仅 HIL 初始化身份显示，运行冻结|
|src/interface/human_interface.h|变动|同基线|仅 HIL 初始化身份显示，运行冻结|
|src/logging/logger.cpp|变动|演进|借用当前列格式，替换时间戳|
|src/main.cpp|变动|演进|条件入口，跳过物理初始化及输出循环|
|src/parameters/control_parameters.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/parameters/control_parameters.h|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/parameters/parameter_registry.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|src/parameters/parameter_service.cpp|变动|演进|适配现有 IMU 整组验证、延迟写及配置快照，启动禁止回写，运行拒绝 PARAM|
|src/parameters/parameter_service.h|变动|演进|适配现有 IMU 整组验证、延迟写及配置快照，启动禁止回写，运行拒绝 PARAM|
|src/sensors/sensor_processing.cpp|变动|演进|复用差分和滤波，注入空速有效时间|
|src/sensors/sensor_processing.h|变动|演进|复用差分和滤波，注入空速有效时间|
|src/system/flight_lock.cpp|同基线|演进|沿用 HEAD，保留当前控制与参数语义|
|tools/ground_station/build.ps1|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/main.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/parameter_view.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/protocol.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/radio_calibration.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/serial_worker.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/start.cmd|变动|演进|沿用当前启动器，弃用旧盘符与私有运行时|
|tools/ground_station/station_protocol.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|tools/ground_station/terminal_filter.py|同基线|演进|沿用现有普通 GUI、下载和校准，共用协议与串口线程|
|src/hil/hil_adapter.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_adapter.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_clock.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_clock.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_control_lifecycle.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_control_lifecycle.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_entry.cpp|新增|无|仅 HITL 环境编译，移除参数指纹|
|src/hil/hil_entry.h|新增|无|仅 HITL 环境编译，移除参数指纹|
|src/hil/hil_firmware_backend.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_firmware_backend.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_network.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_network.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_network_identity.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_observation.cpp|新增|无|仅 HITL 环境编译，增加阶段和机号|
|src/hil/hil_observation.h|新增|无|仅 HITL 环境编译，增加阶段和机号|
|src/hil/hil_output.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_output.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_profile.cpp|新增|无|仅 HITL 环境编译，移除参数指纹|
|src/hil/hil_profile.h|新增|无|仅 HITL 环境编译，移除参数指纹|
|src/hil/hil_protocol.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_protocol.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_serial_hooks.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_serial_hooks.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_serial_phase.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_serial_phase.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_session.cpp|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|
|src/hil/hil_session.h|新增|无|仅 HITL 环境编译，采用 V2 多机锁步|

- 板端配置位于 src/config/hil_config.h，机数来自 src/config/aircraft_config.h。platformio.ini 在普通和普通调试环境排除 src/hil，仅 teensy41_hil 通过 file:// 加载 tools/teensy_hitl/lib/QNEthernet 0.32.0（AGPL-3.0-or-later，保留 LICENSE）。普通调试保留 tools/teensy_debug/lib/TeensyDebug。
- src/hil/hil_topology.h 计算每个节点的上下级关系。主机按深度生成阶段顺序，三机保持原九轮。非三机 Simulink 生成器和模型限制见 [切换机数](#切换对象和机数)。
- 固件 hil_session.cpp 由 QUIESCE 触发 resetControl，重复请求命中本拍或上拍缓存。hil_clock.cpp 只给通信时钟加 10 ms，控制 dt=0.002。hil_adapter.cpp 将 deg 和 deg/s 转 rad 和 rad/s，用负滚转、正俯仰、负航向生成 WXYZ，对应 sensors/filters.cpp 的公开姿态反号。A 收八通道，各从机通过机间帧取指令。输出顺序为左副翼、右副翼、升降、油门、方向，单位 μs。当前默认通道反向仅第一路，mode=0，范围 1000–2000，trim 1500。实板存储参数未知，超出 HELLO 契约仍拒绝。
- 地面站沿用当前 main.py，适配旧 hil_station.py 的身份、配置、遥测、日志。弃用 launch_hil.py 及 start_hil.cmd/ps1 的旧工具目录、映射盘符与私有依赖。当前固件的 SD 浏览与校准只在普通模式保留。

</details>

## 实施记录

### 2026-12-22 flexible 升降舵对齐 INDI

仅更新柔性对象的升降舵，采用相对配平上下各 20°、30 ms 纯延迟、15 ms 时间常数及后向欧拉递推。主工作树生成的脚本与遥控模型均为 [12 24 20 20]，multibody 仍为 [12 24 15 30]。3/5 机正反满行程下，mock PWM 回放与直接角度回放的观测误差为零。第 16 拍末首次更新舵偏，第 17 拍末首次改变动力学观测。三机从原始 PWM 逐拍复算的最大升降舵误差小于 1e−12°，HITL 默认 PID 的前 8 秒离线回放与 Simulink 观测完全一致。

**当前三机默认工况不能稳定跑完。** 正式 HITL 工作树的 PID 在约 8.33 秒时求解中止。保持当前参数和 6/15 秒切换的俯仰指令，在临时副本加载 flexible 分支 d6024ca 的控制律，分别设置增稳 PID / INDI。原升降舵与仅取消纯延迟的对照组均完成 24 秒，对齐后的两组均在指令第一次切换前出现增幅振荡，随后求解中止。下表为 A 机结果，时刻为最后成功推进的步数乘 2 ms。失稳后的大角度不作物理解释。

|柔性对象升降舵|PID|INDI|
|---|---|---|
|原上偏 15°、下偏 30°，0 ms 纯延迟，20 ms 时间常数|完成，最后 1 秒峰峰值 0.006°|完成，最后 1 秒峰峰值 0.011°|
|上、下各 20°，30 ms 纯延迟，15 ms 时间常数|8.322 s|8.422 s|
|仅本机对照，上、下各 20°，0 ms 纯延迟，15 ms 时间常数|完成，最后 1 秒峰峰值 0.013°|完成，最后 1 秒峰峰值 0.013°|

另用上次“柔性1”参数、旧 PWM 换算链和 1/4 秒阶跃复测，三机 INDI 在 3.744 秒后求解中止，PID 虽完成 30 秒也已发散。详情、每拍数据和日志见本机 runs/flexible-indi-actuator/。正式模型保留 30 ms 纯延迟。未修改控制律、正式参数表或实物飞控。

### 2026-12-21 flexible 三机 24 秒俯仰阶跃

`initHIL.m` 默认执行 `pitch_step`，时长 24 秒。正式例程与上次延长试验的初始观测和 8 路遥控输入逐拍对照一致。旧记录中第 1 秒和第 4 秒切换的俯仰试验沿用当时的时间表，不与本次结果混算。

A、B、C 的 `Kp_pitch_rate` 保持试飞值 0.31512678，`Kd_pitch_rate` 保持 0.018。外环 `Kp_pitch_angle` 从 8 调至 7.35，`B_loop_pitch` 从 0.075 调至 0.08。内环 `Ki_pitch_rate` 从 0.30 调至 0.315，`Kff_pitch_rate` 从 0.02 调至 0。保留空速、滚转、舵机和对象参数。

本机 SIL 从 `initHIL` 完成 12000 拍。三机导入掩码为 7，全部机载观测和舵面指令与选中的试验逐拍相同。三机平均俯仰角的抬头峰值从 5.423° 降至 5.336°，回落最低点从 2.557° 提高至 2.639°。以三机全部进入指令 ±0.2° 并保持到下一次切换或结束为准，抬头用时从 1.296 秒增加到 1.468 秒，回落用时从 1.260 秒增加到 1.452 秒。全程平均俯仰角的平均绝对误差从 0.223° 增至 0.230°。本次选择优先减小超调，未验证实物尾翼振动。曲线、CSV 和仿真输出保存在本机 `runs/flexible_tuning_20261221_111727/pitch_24s/`。

### 三机参数表目录调整

三机空速闭环参数表位于 `plants/flexible/params/{A,B,C}/params.cfg`。`initHIL.m` 的 [13] 只控制是否导入，目录由模型名决定。

### 2026-12-21 flexible 三机启用空速控制

最初复制白鹿原“柔性1”的 A、B、C 参数表时，仅修改空速控制开关和 CRC32。每机 136 项，保留俯仰角速度积分上限 0.8 和当时的模型推力斜率 0.01 N/μs。下述对照数据来自后续空速参数整定之前。

用 `initHIL.m` 默认滚转阶跃运行 5000 拍，另跑俯仰阶跃 25000 拍。两次 SIL 会话三机均确认导入，掩码为 7。俯仰阶跃保持与前次相同的杆量，最后 5 秒 A 机平均空速由 18.98 降至 13.12 m/s，三机平均俯仰由 2.32° 提高至 2.98°。目标空速为 12.2 m/s。按[空速控制器](../../src/airspeed/throttle_controller.cpp) 复算，积分项约在 10.52 秒达到 −0.3 下限，末段 A 机油门约 16.26%。未调整控制增益。对照曲线及 CSV 保存在本机 `runs/flex1_airspeed/`。

### 2026-12-21 flexible 三机俯仰跟踪误差排查

仅在本机 SIL 运行 `pitch_step`，舵机时间常数 20 ms，无纯延迟。滚转指令全程为 0°，1 秒时俯仰从 3° 增至 5°、油门从 30% 增至 35%，4 秒时恢复。各运行 50 秒，下表统计 45 至 50 秒的三机平均值。对照仅用临时副本或本次仿真设置，未改飞控和正式参数表。

|设置|会话号|空速 (m/s)|俯仰角 (°)|指令减实测 (°)|
|---|---:|---:|---:|---:|
|柔性1 原参数|89307106|18.98|2.322|0.678|
|柔性1 仅将各机 `i_limit_pitch_rate` 从 0.8 调至 1.6|2853162334|18.35|2.970|0.030|
|柔性1 仅将 旧模型推力斜率 从 0.01 调至 0.002 N/μs|1367069441|9.62|2.981|0.019|
|主代码默认参数|2362240529|18.86|2.401|0.599|

按 [俯仰 PID](../../src/control/pitch_pid/pitch_pid_controller.cpp) 和角速度滤波器从姿态及角速度日志复算，柔性1 原参数的 A、B、C 机分别约在 18.97、8.14、8.12 秒达到角速度误差积分上限 0.8 rad。末段积分项最多提供约 3.44° 升降舵上偏，实际平均上偏约 3.78°、4.01°、4.00°。剩余控制量依赖非零角度误差产生的目标角速度。推力映射在 10 m/s 配平推力上额外叠加了 30% 油门的 1.50 N，改变了工作点。两组临时设置仅用于定位原因，推力斜率仍需实测标定。本机图表和逐拍数据见 `runs/lag20-20261221/pitch_evidence.png` 和同名 CSV。

### 2026-12-21 两种模型统一采用 20 ms 一阶惯性

按旧版 flexible 的 0.02 s 时间常数，移除两种模型左右副翼和升降舵的纯延迟及指令队列。每个舵面独立保存一个实际偏角。保留 PWM 标定、舵面行程、配平角和推力动态。未改飞控控制律、参数表或 `initHIL.m`。旧版构建标记失效，需重新执行 `buildHIL`。

本机已执行 `buildHIL`，三机脚本、遥控模型和遥控校准模型共 5 个均通过编译与代数环检查。21 路正负阶跃与连续一阶解析解在 2 ms 采样点的最大归一化误差小于 3.34×10⁻¹⁶。

用主代码默认参数和“柔性1”参数分别运行三机 SIL。滚转工况于 1、4、7 秒切换到 +5°、−5°、0°。俯仰工况于 1 秒由 3° 增至 5°，油门由 30% 增至 35%，4 秒恢复。共 8 组，每组运行 10 秒、5000 拍。三机全部舵角与独立卷积计算的最大差小于 5.84×10⁻¹⁶ rad，油门通道检查通过，flexible 离线回放的观测差为 0。下表每列取对应工况 10 秒时的姿态，单位为度。

|对象|参数|滚转阶跃末端 A / B / C|俯仰阶跃末端 A / B / C|
|---|---|---|---|
|multibody|默认|1.78 / 1.63 / 1.73|2.81 / 2.81 / 2.81|
|multibody|柔性1|4.41 / −2.93 / 11.34|2.78 / 2.78 / 2.78|
|flexible|默认|0.11 / 0.02 / 0.21|2.44 / 2.43 / 2.43|
|flexible|柔性1|0.12 / 0.17 / 0.08|1.93 / 2.03 / 2.03|

三机 multibody 共用一个俯仰角。导入“柔性1”后，multibody 左右机滚转仍有明显偏差，flexible 的俯仰在 10 秒时比指令低约 1°。仿真记录及曲线保存在本机 `runs/lag20-20261221/`。未接入实物飞控。

将 flexible 的 4 组仿真延长到 20 秒，前 10 秒滚转和俯仰与短测逐拍一致。10 至 20 秒内，滚转角绝对值均小于 0.22°，默认参数下左右机仍有小幅反向振荡。俯仰阶跃在 20 秒时的 A / B / C 分别为默认参数 2.40° / 2.49° / 2.49°、“柔性1”参数 2.32° / 2.35° / 2.35°，均低于 3° 指令。

### 2026-12-21 历史试验，30 ms 纯延迟与 15 ms 一阶惯性

按《舵机动态模型与高速摄影试验报告》及用户指定值，两套对象均使用 30 ms 纯延迟和 15 ms 时间常数，替换多体直接使用目标角、柔性仅用 20 ms 一阶惯性的旧实现。两套模型均保持原先的静态行程、配平及油门响应。未改控制律、固件和实验参数。

执行 buildHIL。21 路正负阶跃的最大归一化误差为 3.34×10⁻¹⁶ 以内。三机两种模型分别使用默认参数和“柔性1”各运行 5000 拍，舵面记录与独立卷积计算的最大差小于 1.5×10⁻¹⁵ rad。flexible 离线回放观测差为 0。1、4、5、7 机 multibody 及 5 机 flexible 各运行 600 拍，舵角与油门检查通过。

三机 loopback 另跑 600 拍，multibody 和 flexible 均完成。舵角与独立计算的最大差分别为 8.68×10⁻¹⁸ rad 以内和 0，油门检查通过。以下滚转结果来自 SIL，未接入实体飞控。

|三机模型|参数|会话号|10 秒滚转阶跃观察|
|---|---|---:|---|
|multibody|默认|777330355|末拍 A/B/C 为 1.90°、1.73°、1.84°|
|multibody|柔性1|2207579564|末拍 A/B/C 为 4.51°、−2.77°、11.33°|
|flexible|默认|1320787272|7.032 s 首次出现滚转绝对值超过 10°|
|flexible|柔性1|3973170372|6.704 s 首次出现滚转绝对值超过 10°|

在独立测试模块中保持相同工况与参数。时间常数 15 ms、纯延迟 0 ms 时，三机 flexible 默认和“柔性1”两组最大滚转绝对值分别为 5.98°、5.99°。纯延迟 30 ms、时间常数 20 ms 时，两组仍出现大幅振荡。对照表明这组闭环对延迟敏感。大角度阶段已远离配平工况，不将峰值解释为实机预测。

时间常数固定为 15 ms 时，三机 flexible 使用“柔性1”参数进行俯仰阶跃。只给升降舵加 30 ms 纯延迟，7.806 s 首次有飞机俯仰低于 −10°。副翼和升降舵均加延迟时为 6.698 s。只延迟副翼或两者均不延迟时，10 s 内均未出现上述发散，结束时俯仰仍比 3° 指令低约 1°。曲线、CSV、仿真记录在本机 `runs/servo-20261221/`。

### 2026-12-21 舵面行程与模型输入

主机按各机通道标定逆算舵面指令，模型内置副翼 −12° 至 +24° 和升降舵 −15° 至 +30° 行程。保留 flexible 的配平角和一阶响应。未修改飞控主代码、参数表、SD 或 initHIL 中的设置。检查双向安装的 722 个三点 PWM 样本和两点模式，示例 1500/1300 μs 对应 −5°/+15°。重新运行 buildHIL，所有支持机数的 14 个脚本及遥控模型都包含 Surface_angles。

三机 `roll_step` 每组 5000 拍，按原始 PWM 和通道参数逐点复算的模型输入最大误差为 0。flexible 的舵机一阶递推最大误差为 3.56×10⁻¹⁵° 以内，用模型输入离线回放的观测差为 0。下表为 10 秒末各机滚转角，单位为度。仿真曲线、CSV 和记录保存在本机 `runs/angles-20261221/`。

|对象|参数|会话号|A|B|C|
|---|---|---:|---:|---:|---:|
|multibody|默认|1835762145|1.687|1.545|1.647|
|multibody|柔性1|3620833957|4.317|−3.110|11.371|
|flexible|默认|3456722968|0.113|0.019|0.210|
|flexible|柔性1|2469712206|0.121|0.166|0.077|

两种对象三机 mock 及 1、4、5、7 机 multibody 和 5 机 flexible 的 SIL 短测均完成 600 拍，逐拍检查角度和油门通过。只验证了本机仿真。下方 12 月 17 日记录采用旧的标称 PWM 换算。

### 2026-12-17 本机 SIL 闭环

在 HITL 主工作树使用 MATLAB R2025b、MinGW64 和 Python 3.13 执行 `buildHIL`。编译 43 个 C++ 源文件（含桌面入口），生成三机独立 DLL。三机脚本、遥控和标定共 5 个模型通过构建检查。为隔离硬件驱动，在 radio_comm、sensor_processing 和 debug_print 中增加 SIL 条件编译。三个文件在 teensy41、teensy41_hil 两个环境下均通过 ARM 语法检查。未生成固件、连接实板、写 SD 或修改 Tony 原工程及依赖。

实测 `script/roll_step`，10 秒，2 ms 一拍。四组均为 5000 拍，每机计算、提交各 5000 次，退出掩码 7，无协议错误。启用导入时每机返回 27 个分片应答，参数确认掩码 7。下表取模型 10 s 终态，单位为度。曲线和采样值见本机 `runs/sil-roll-20261217/roll.png` 和 `roll.csv`。

|对象|参数|会话号|A|B|C|
|---|---|---:|---:|---:|---:|
|multibody|默认|3275668991|1.317|1.286|1.286|
|multibody|柔性1|2045292786|−0.394|−9.480|9.037|
|flexible|默认|2813305670|0.186|−3.854|4.202|
|flexible|柔性1|919874861|0.052|−0.036|0.141|

flexible 默认参数下外侧机出现持续振荡，最后 1 秒 B 机滚转在 −5.76° 至 6.51° 之间。改用柔性1后 B 机在 −0.044° 至 −0.021° 之间。multibody 导入同一组表时左右机存在明显滚转差异。上述数据只对应这次仿真工况。

保持三机 flexible 模型打开，依次开启和关闭参数导入，分别再运行 5000 拍。两次的全部 PWM 和观测值与各自独立运行的记录逐点相同。

保留主宏为 3，在临时源码副本和 `runs/sil-count-<机数>-20261217/` 头文件快照上验证其他机数。multibody 1、4、5、7 机及 flexible 5 机均运行 600 拍，每机计算次数和对象推进步数一致，全机确认结束。三机 mock 另测 600 拍通过。

### 2026-12-17 flexible 主翼实测刚度与重新配平

将三机 12 个、五机 20 个主翼梁单元的 EIy、GJ、EIz 从 10、5、50 更新为 40、70、200 N·m²。仅离线配平将迭代容差收紧到 1e-12，运行时仍为 1e-9。三机和五机分别迭代 4 和 5 次，完整方程残差无穷范数分别为 1.40e-15 和 1.35e-15。已重新编译 flexible_mex 和 flexible_sfun。两种构型均通过 flexible_mex 的 2500 步中立 PWM 平飞检查和 100 步首舵微扰检查。未接入实板，未修改 Tony 原工程或依赖库。

### 2026-12-16 虚拟参数经有线 UDP 按会话导入

有线网卡 192.168.10.1 上三板均回复 HELLO 并确认 ABORT，固件 0x26102804 的标志值均为 7，未报告载入 SD 表或支持网口导入。未向旧固件发送参数或启动控制。主机通信 MEX 在临时目录编译，Simulink 三机回环逐字节核对 3333、3336、3335 字节，10 拍提交与推进，参数确认与退出掩码均为 7。ARM 语法检查通过。使用参数注册表的模拟存储运行板端代码，三机均通过重复分片、正常退出、断线、超时、CRC 错误、不完整传输、冲突分片和关闭导入检查。B 表中的机间命令调试开关按 HIL 约定在 RAM 中关闭。尚未在更新固件后的实板上验证导入、闭环和 SD 文件不变性。

### 2026-12-16 滚转曲线排查与试验参数导入

旧版脚本默认使用 bench，当时默认使用 loopback。会话 812653273 的 5000 拍共 75000 个 PWM 值与 Python preset 全部一致。A、B、C 末次送入协议的滚转角为 66.16°、51.93°、79.96°。这一运行只能反映预设输入下的多体响应。初始化增加回环提示和 `[13]` 参数表入口。MATLAB 读取“柔性1”三份表，每份 136 项，CRC32 均通过。未重新编译或运行实板。

### 2026-12-16 主机编译进度

使用 [compileHILMex.m](scripts/compileHILMex.m) 汇总编译任务并显示百分比、已完成数、总数和当前模块。通过 `mex -silent` 隐藏重复的编译器与成功提示，保留警告和错误。本次未重新编译或测试。

### 2026-12-16 精简主机构建

移除通用回放 S-Function 和多体离线回放 MEX，主机构建目标从 8 个减至 6 个。UDP 通信单独编译，两类动力学模型在同一阶段编译。本次调整未重新编译或测试，以下回放数据来自调整前的版本。

### 2026-12-16 主机构建与验证源码分离

- 通用回放 S-Function 移到 `host/protocol/runtime/`，多体回放 MEX 移到 `plants/multibody/cpp/mex/`，端点检查移到 `host/interfaces/`。三份源码移动前后的 SHA-256 一致。`buildHIL.m` 和 `scripts/buildHILModels.m` 均已去掉验证目录的路径依赖，批处理只在执行验证任务时加载该目录。
- 主工作树的 `python scripts/run.py build` 在 `20261216-153442-build` 通过。另在 `20261216-153531-noverification` 仅复制机数头文件、两个 MATLAB 入口和 `host/`、`plants/`、`scripts/`。无旧 MEX、运行记录或验证源码。独立 MATLAB R2025b 执行 `buildHIL`、`initHIL`，三机多体 10 秒和柔性 2 秒均完成，各板提交数一致，退出掩码均为 7。副本内执行 `python scripts/run.py models --verify-count 4` 通过，主宏保持 3。缺少验证源码时，`short` 在启动 MATLAB 和模拟器前给出提示。
- 保留验证源码的主工作树在 `20261216-154005-short` 完成 `python scripts/run.py short --plant multibody`。2500 步提交与推进一致，C++ 回放状态最大绝对差 1.42e-14，Simulink 离线回放观测最大差 0。本轮仅使用 Python 回环，未连接实板或编译固件。

### 2026-12-16 文档整合

将使用教程、数值验收、迁移对照、实施记录、七阶段提示词和 196 条输入校验值统一收录到 `tools/teensy_hitl/README.md`。原先的历史记录保留当时的命令和目录名称，当前用法见[首次构建](#首次构建)和[独立回归](#独立回归)。已核对原有表格、代码块、章节链接和校验清单。

<details>
<summary>台架网络、实板握手和版本校验</summary>

### 2026-12-16 15:01　首次有线台架检查

- 主工作树 HITL，主宏为 3。Windows 检查 Get-NetAdapter、Get-NetIPAddress、Get-NetRoute、Get-DnsClientServerAddress。Realtek 有线口 21 已连接，1 Gbps，DHCP 启用，IPv4 为 169.254.253.128/16。WLAN 为 192.168.10.151/24，默认网关和 DNS 均为 192.168.10.1，飞控目标网段路由指向 WLAN。
- 阻塞。主机尝试用 Python UDP socket 仅绑定 192.168.10.1:14550，返回 WinError 10049。src/config/hil_config.h 与 src/hil/hil_network.cpp 限定该来源。未向当前 WLAN 下的 .10、.11、.12 发送测试帧，未修改网卡、路由、固件或持久化的 loopback 默认值。
- 离线通过。在仓库根目录执行 python tools/teensy_hitl/runs/bench_preflight_20261216.py，独立 MATLAB R2025b 仅在内存选择 bench 并关闭开窗。CoFly_multibody_3_RT 的初始化、4 个 UDP 端点、禁用自动模拟器和模型图更新通过。日志见 runs/20261216-150014-bench-preflight/matlab.log。
- 实机握手和动力学运行未执行。下一步需使有线台架与 WLAN 的地址段互不冲突，再检查主机来源、三板身份与通信。

### 2026-12-16 15:04　指定 Realtek 有线网卡复测

- 仅使用 Realtek PCIe GbE Family Controller（以太网，ifIndex 21，1 Gbps），在 Windows 上以 169.254.253.128 为源，指定接口调用 ResolveIpNetEntry2。192.168.10.10、.11、.12 三个 ARP 应答依次为 02:43:46:48:03:01、02:43:46:48:03:02、02:43:46:48:03:03，与 src/hil/hil_network_identity.h 逐一匹配。三板的有线邻居解析通过。
- 首次检查在 A 应答后，将 Windows 套接字选项的读回值按网络字节序解析，导致本地断言失败。改用整数直接读取 IP_UNICAST_IF 后，三次均返回 21。各自 UDP bind(192.168.10.1,14550) 仍返回 WinError 10049。未调整网卡，未发 HIL 控制报文。ARP 应答不能替代固件 HELLO 和锁步验证。

### 2026-12-16 15:07　更改有线 IP 后的实板握手（补记）

- Realtek 21 已使用 192.168.10.1/24，三台目标路由、ARP 和 UDP 绑定通过。20261216-150701-bench-wired 的 MATLAB 会话在 HELLO 收到 A 板 Contract=2，提交及推进均为 0，未执行后续 10 s 工况。临时 Python 诊断的第一版将源、目标机号写反，相关超时不作为判断依据。纠正后 20261216-151055-wired-hello.json 记录 A、B、C 三机握手均返回 Contract=2。此时板端未发送 HELLO_ACK，无法据此判断其固件版本。用户要求暂停，待自行重新烧录。

### 2026-12-16 15:17　取消 HELLO_ACK 固件版本号固定值校验

- 按用户确认移除 PC 接收端的 FIRMWARE 常量和偏移 20..23 的相等性判断。固件版本字段保留，原指纹保留位继续忽略。帧长、CRC、协议版本、Schema、步长、时基、机数、机号、就绪标志和 PWM 合同不变。板端仅修订注释，未更改发送逻辑或 HELLO 条件。未执行固件编译、烧录或实板重测。
- 在 tools/teensy_hitl 运行 python -B -c "import sys;sys.path.insert(0,'verification');import native;native.receiver()"。先加入版本号 0、0x26102802、0xdeadbeef、0xffffffff 的四个正例和版本号不同且 Schema 或 CRC 错误的负例。修改前四个正例均失败，修改后真实 C 接收端全部 28 例通过。
- 运行 python -B runs/test_versions_20261216.py。R2025b 隔离重编 cofly_rt_lockstep_sfun.mexw64。20261216-151643-mixed-mock/mock.log 三板分别上报 0x26102802、0xdeadbeef、0xffffffff，20261216-151643-mixed-firmware/multibody.json 记录 5 秒三机回环完成 2500 步，三板分别提交 2500 次，退出掩码 7，重试、拒绝、重复均为 0。C++ 回放状态最大差 1.42e-14，离线 Simulink 观测差 0。

</details>

<details>
<summary>目录迁移、通用机数和主机构建</summary>

### 2026-12-16　阶段 7 后续 · 固定 Tony 顶层模型

- 仍在主工作树 HITL，HEAD 3b38f89。开始时已有上轮的 14 个受跟踪文件改动、地面站 hil_station.py 和未跟踪的 tools/teensy_hitl 目录，保留既有工作。以下命令均在 tools/teensy_hitl 目录运行，MATLAB R2025b Update 5 独立启动，端点限于 127.0.0.1 至 .4。未修改 Tony 原件或库副本。
- 在 initHIL.m 与 host/initialization/coflyRtInitWorkspace.m 增加 Plant 选择，保留 aircraft3 默认值。Tony 使用三机构型与 2 ms 广义 α，禁用旧模型的制导占位。StopFcn 单独保存 Tony 终态。原多体模型继续使用 8 输出的通信模块。Tony 显式增加第九输出记录上一拍通信耗时。tony_sfun 新增实际舵角和推力、主翼节点位移及梁内力和力矩，未改线上 21 维观测和积分方程。
- `python scripts/run.py build --plant tony` 在 runs/20261216-093852-tonybuild 编译成功。`python scripts/run.py models --plant tony` 初次在 runs/20261216-094115-tony-models 遇到无效颜色 lightGreen，改用 RGB 后 runs/20261216-094153-tony-models 两份均编译通过且无代数环。首次 `python scripts/run.py short --plant tony` 在 runs/20261216-094409-tony-short 完成 2500 拍，C++ 和 Simulink 离线重放最大差均为 0。
- 根据导出的图调整图例、纵轴自动缩放、连线标签和子系统预览。runs/20261216-094546-tony-models 重建遇到旧 SLX 同名警告，生成时加载模板后从隔离会话的搜索路径移除模型目录。runs/20261216-094838-tony-models 最终 2/2 通过，重载检查每份 8 个 Scope 的分图、标题、单位及回环端点，保留 PNG 预览和 previous_*.slx。生成器仅在明确执行 models 时更新 Tony 文件。
- `python scripts/run.py rc-check --plant tony` 首次 runs/20261216-094651-tony-rc 的 From Workspace 关闭插值后不能在最后一帧外推，改为末值保持。runs/20261216-094747-tony-rc 以合成六轴输入通过 300 拍回环，八通道最大差 0，自动归档及重新加载原摇杆源通过。后续调整测试序列，让模拟 A 板采样的第 0、249 拍具有不同输入。
- 最终 `python scripts/run.py suite --plant tony` 在 runs/20261216-094930-tony-suite 的 7 个会话全部通过。65 s、32500 拍净墙钟 30.903 s，10 拍超过 2 ms。2 s 限速 1.9988 s。配平与脉冲均通过实际舵角、推力递推、翼节点三维位移、梁局部六分量终值、通信耗时与输入日志检查。所有正常会话观测与回放差 0，77777 在缺 C 时严格停在第 4 步，重置通过。详见 tony.json、mock_loopback.json、short-monitors.mat 和 pulse-monitors.mat。
- `python scripts/run.py suite --plant aircraft3` 在 runs/20261216-095055-suite 的原 10 项通过，65 s 墙钟 30.833 s，重放最大状态差 1.42×10⁻¹⁴。另跑 `python verification/native.py`，17/17 帧互读及 23/23 接收端用例通过。
- RC 改用两组不同的模拟板抽样后，runs/20261216-095247-tony-rc 与 runs/20261216-095557-tony-rc 均通过，模拟 A 板第 0、249 拍 CH1 依次为 0.75、−0.75，全部八通道与预期一致。前一次批处理设置 OpenModel=true，0.6 s 用时 1.081 s，最长拍 422.81 ms，主要在提交后。自动验证改为只加载模型后 0.599 s，最长拍 11.20 ms。手动入口仍设 OpenModel=true。使用合成信号，未接触真实 USB 设备。
- 对统一入口增加桌面检查。runs/20261216-095352-entry 与 20261216-095501-entry 在多体脚本顶层的 Open 断言失败，等待 10 s 后仍为 off。改在隔离的 MATLAB 桌面进程运行，20261216-095636-entry-ui 复现。20261216-095818-entry-ui 查到两份多体 SLX 保存的活动视图都是 LoadChain/AeroCoeff，打开后 gcs 与 SLX 的活动页 SID 235 一致。显式打开顶层后测得 Open=on。两份 Tony 和独立标定模型原本都打开顶层。现在共用初始化函数仅在请求打开窗口却没有显示顶层时调用 open_system(modelName,'force')，无需修改旧 SLX。
- `python runs/20261216_desktop.py` 启动本次专用的隔离桌面会话。最终检查脚本存于 runs/20261216-095939-entry-ui/testEntry.m。运行默认 initHIL，再使用同一 hilCfg 更换对象和输入方式，5/5 个顶层窗口均为 Open=on。仅对 Tony 脚本运行仿真，SID 2775587386，2500/2500 拍，模拟三板计数一致，自动归档成功。仿真 5 s 实耗 3.921 s，15 拍超过 2 ms，最大 188.952 ms。见同目录 matlab.log、tony.json 和 rt_run_*.mat。真实摇杆、台架、控制器闭环和硬实时保证仍未验证。
- 已更新 README、柔性模型教程和验收总表。完成 git diff --check、git status --short --branch --untracked-files=all、git check-ignore、文档相对链接及 Python 编译检查。HITL 目录现有 683 个待跟踪文件，含新增的两份 SLX 和两份验证函数。五份 host/models 模型的 SHA-256 在最终生成后与回环、离线回放和桌面运行后相同。再次执行 `python scripts/isolate.py "$tony"`，原件 18/18、库成员 178/178 复核通过。主工作树与分支未变，无暂存、提交或推送。

### 2026-12-16　板端源码、模拟器与专用库目录调整

- 按本次目录要求更新阶段 2 的文件位置。主工作树 HITL，HEAD 3b38f89。开始时保留了已有的 14 个受跟踪文件修改、地面站 hil_station.py 和未跟踪的 tools/teensy_hitl 目录。板端 27 个模块文件移到仓库 src/hil，配置移到 src/config/hil_config.h。模拟器移到 tools/teensy_hitl/host/mock，调试编译脚本移到 tools/teensy_hitl/scripts/build_flags.py。
- 两个专用库分别位于 tools/teensy_hitl/firmware/lib/QNEthernet 和 tools/teensy_debug/lib/TeensyDebug。根目录 lib 和多体 MATLAB 库位置不变。迁移前后核对 SHA-256，板端模块、配置、模拟器与两库共 232 个文件内容相同，.vscode 中 4 个文件也相同。同步更新 platformio.ini、调试库检查、调试优化路径、测试脚本、使用说明和迁移对照。修正原 include_dir 在 src 后多出的中点，保留默认环境 teensy41。
- 仓库根目录执行 `python tools/teensy_hitl/scripts/firmware.py`。PlatformIO Core 6.2.0、Teensy 5.0.0、GCC 11.3.1。runs/20261216-102150-pio 中 4/4 编译通过。按 teensy41、teensy41_debug、teensy41_hil3、teensy41_hil3_debug 顺序，src/hil 编译单元数为 0、0、13、13，脚本记录的 HITL 符号数为 0、0、59、66。检查各环境库归档、.piopm 来源及依赖源码，与新路径相符。额外的 nm 检查在沙箱内遇到 Windows DLL 重定位错误，使用本机工具只读复核成功。以太网符号仅存在于两个 HITL 环境，调试入口仅存在于两个 debug 环境。
- 仓库根目录执行 `python tools/teensy_hitl/verification/native.py`，17/17 跨语言用例、23/23 接收端用例通过。在 tools/teensy_hitl 执行 `python scripts/run.py short --plant aircraft3` 和 `python scripts/run.py short --plant tony`，对应 runs/20261216-102220-short 和 runs/20261216-102345-tony-short。两个对象均由新路径启动 Python 三板模拟器，SID 4118075412 和 1184163488，各板提交 2500 次，动力学推进 2500 步，退出掩码 7，离线 Simulink 观测最大差均为 0。编译与短测有时间重叠，本轮仅核对功能。未连接或烧录硬件。
- 检查 git diff --check、git status、git check-ignore、Python 语法及文档链接，迁移目标可跟踪。未暂存、提交或修改 Tony 原工程。

### 2026-12-16　通用 HIL 与机数联动

- 继续在原主工作树 HITL（3b38f89）保留既有修改。按后续要求用 `teensy41_hil` 统一板端构建，移除 HIL 调试环境，保留普通调试。正常编译、主机和模拟器都读取 src/config/aircraft_config.h 的 COFLY_AIRCRAFT_COUNT。主文件保持 3。三机沿用已有模型，其他机数按需生成到运行目录或 _work。多体复用左右机身与滚转铰链参数，未提供不同机数的独立实测配平。Tony 明确拒绝缺失数据的机数，仅 3、5 可用。
- 仓库根目录执行 `python tools/teensy_hitl/scripts/firmware.py --matrix`。runs/20261216-103053-pio 的 5 个隔离编译和 3 个正常环境全部成功。PlatformIO Core 6.2.0、Teensy 5.0.0、GCC 11.3.1。仅 HIL 链接以太网库，仅普通调试链接 TeensyDebug。未上传。以下命令相对 tools/teensy_hitl。
- `python scripts/run.py build --plant tony` 和 `python scripts/run.py build` 在 103449-tonybuild 和 103848-build 通过，使用 MATLAB R2025b Update 5、MinGW 8.1.0。下文时间短名均对应 runs/20261216- 前缀。models --plant tony --verify-count 5 和 models --verify-count 1 分别在 104200-tony-5-models 和 104232-multibody-1-models 通过，各两份脚本及遥控模型无代数环。机数回归使用运行目录中的头文件副本。
- `python verification/native.py` 验证 5 种机数共 20 个节点的会话、重复请求、错机数和网络身份，以及接收端 23 个帧用例。地面站隐藏窗口自测 104517-station 在新增连续 DATA 后等待 CONFIG，测试驱动原来只发送一组 DATA。补齐真实 CONFIG 响应并检查其机数。后续继续验证多机回环及默认三机。

- 地面站 `..\ground_station\.venv\Scripts\python.exe verification/station.py` 在 104611-station 普通和 HITL 两个窗口均通过，包含机数 1、3、4、5、7 的 DATA 与 CONFIG。只使用内存串口。主机入口 `python scripts/run.py counts` 在 104928-counts 验证 Python、MATLAB 各 18 个对象与机数组合。Tony 仅允许 3、5。非法组合在加载模型前拒绝。
- `python scripts/run.py suite --verify-count N` 通过 104524-multibody-1-suite、104338-multibody-4-suite、104719-multibody-5-suite 和 104615-multibody-7-suite。另加 `--plant tony` 在 104431-tony-5-suite 通过。每组 5 s、缺末板确认、重启三会话均通过，回放末值最大差 0。七机平均 2.407 ms，通信占 2.154 ms，低于 500 Hz，详见验收总表。未调整协议或步长来缩短时间。
- `python verification/tony.py runs/20261215-214618-reference` 与 `python scripts/run.py verify --reference runs/20261215-214618-reference` 在 104651-native 和 104947-verify 通过。读取已有独立基准，3、5 机的 2、5 ms 各 6 工况共 336 步。C++ 的状态最大绝对差 5.51e-13、导数 8.46e-10、观测 7.48e-14。3 机 15 路和 5 机 25 路各自正负扰动均通过。
- 主宏 3 的 `python scripts/run.py short --plant multibody` 在 104819-short 通过，`suite --plant multibody` 在 104922-suite 的原 10 项全部通过，65 s 逻辑时长耗时 33.912 s。原三机多体 C++ 回放最大状态差 1.42e-14，Simulink 离线观测差 0。Tony 对应 105152-tony-short 和 105222-tony-suite 的短测与 7 个会话均通过，65 s 耗时 45.546 s，2 s 限速耗时 2.000 s。部分离线核验与长跑有时间重叠，性能仅作本次记录。
- `python runs/fleetAudit20261216.py` 读取本轮指定的五组短测，105319-audit 首次检查状态报文、求解器映射及同目录重建，重建时 MATLAB 提示原文件与新模型同名。改用临时模型名构建后再保存为目标文件。105448-audit 复测无同名提示，按节点逐字节验证 55,000 份 PREPARE，核对各层上下行发送与校验哈希，4 种新增多体构型的姿态、角速度和空速与 multibody_mex 速度映射及旋转矩阵抽样计算的最大绝对差为 1.421e-14。相应断言已纳入 verification/verifyFleetFrames.m、verifyFleetWire.m 与 checkFleet.m。
- `python scripts/run.py rc-check --plant tony` 在 105351-tony-rc 通过，追加 `--verify-count 5` 在 105445-tony-5-rc-check 通过。合成六轴、300 拍的八通道误差均为 0，已核对输出归档与模拟板采样值。多机测试的模拟器与 MATLAB 共用运行目录中的头文件副本，未改主宏。
- `python scripts/run.py rc-check --verify-count 7` 在 105555-multibody-7-rc-check 通过，300 拍，八通道误差、全状态回放差均为 0，观测与求解器抽样最大差 3.553e-15。仅模拟输入，未接 USB。
- 最终复核 `python scripts/isolate.py "$tony"` 通过 18/18 原文件和 178/178 库成员。两份 case 哈希与基准一致。已核对 git diff --check、当前分支、暂存区、文档链接、Python 语法与忽略规则。保留主树已有改动，未新建工作树、提交或烧录。后续实板 UART、真实控制与独立构型标定尚未验证。

### 2026-12-16　主机构建与运行分离

- 沿用主树 HITL 和现有更改，按明确答复将根目录定为 tools/teensy_hitl。移入 lib 的 QNEthernet 共 198 个文件，移动前后逐个 SHA-256 相同，移除空 firmware 并修订 platformio.ini 的本地依赖路径。未调用 PlatformIO 构建或上传。原 MEX、两份旧版柔性顶层和已取代的生成器备份到 runs/20261216-105932-before-buildHIL。
- 两类对象和 Plant 选项统一为 multibody、flexible。保留三机基础图与摇杆标定图作为输入模板，构建产物进入 `build/models/n<机数>`。initHIL 只初始化已构建模型，脚本回环在点击 Run 时启动专属 Python 子进程。独立验证工具仍可使用外部模拟器。原物理基准的来源和原始库函数名保留。
- 空 build 启动 110043-build 编译 8 个 MEX 成功，生成 flexible 时缺少通信模块第九个输出端口。110242-models 五机也复现了端口数量不匹配。原生成器依赖基础工作区的参数，因此把临时值放到新图的模型工作区，接线完成后清除，编译检查同样只写模型局部临时值。110319-models 默认 3 机的 5 份图、110328-models 的 4 机 3 份图、110440-models 的 5 机 5 份图和 110447-models 的 1 机 3 份图均已通过编译、回环端点和代数环检查。上述时间短名对应 runs/20261216- 前缀。
- 110619-models 通过 7 机的三份图，共覆盖 5 种机数的 19 份模型。110426-smoke 与 110631-smoke 通过 3 机两种对象和 4 机多体的连续启动、停止检查。模拟器的 JSON 中每板提交数与 Simulink 保持一致。测试也检查运行前后的模型字节数和修改时间。
- 110831-build 运行统一入口，使用 R2025b 和 MinGW 重新编译所有 8 个 MEX，并生成主宏为 3 的五份模型，全部通过。111205-models 复验 5 机的五份模型，111319-counts 在 Python 和 MATLAB 中各验证 18 种机数与对象的组合。主代码机数仍为 3。独立数值表 case3.bin 与 case5.bin 的 SHA-256 与原基准相符。
- 用 runs/cleanHost20261216.py 在 runs 下建立纯源码测试目录，只复制主机源码、模板、数值表和机数头文件。去除 COFLY 环境变量，使用新偏好目录和默认 MATLAB 路径。110702-clean 从空目录构建并完成默认 10 秒 5000 步，随后测试脚本误将滚转阶跃时长缩为 0.5 秒，触发工况时长校验。保留有效校验，修正测试时长为 2 秒再从头运行。
- 111203-clean 首次安装复测通过。使用新的 prefdir、restoredefaultpath 和空构建目录，执行 buildHIL 后未留下已打开的顶层模型或基础工作区机数变量，随后 initHIL 和 sim(hilModelName) 完成 multibody 5000/5000 步（10 s）。沿用同一批产物，切换 flexible 完成 1000/1000 步（2 s）。两次退出掩码均为 7，丢弃和重复为零，自动归档和模拟器退出正常。测试在同一 Windows 主机的独立目录完成，未更换物理电脑。
- 111329-verify 以 python scripts/run.py verify --reference runs/20261215-214618-reference 对照原始基准。新编译的 flexible_mex 通过 3 机和 5 机在 2 ms 与 5 ms 下的 120 + 48 + 120 + 48 步。只读复核 18 个原文件的 SHA-256、字节长度、修改时间和独立副本，178 个库成员逐一匹配摘要。
- 111539-smoke 使用 python scripts/run.py smoke --verify-count 5 复验 5 机。multibody 和 flexible 各启动 250、20 步，模拟器会话与本次所有提交一一匹配。111557-native 使用 python verification/tony.py runs/20261215-214618-reference 独立编译原生验证程序，全部数值判据通过。状态、导数、观测最大绝对差分别为 5.51e-13、8.46e-10、7.48e-14。另运行 python verification/native.py，5 种机数、20 个节点、接收端 23 例均通过。这两个命令只编译 PC 验证程序，未构建主代码固件。
- python scripts/run.py suite --plant multibody 在 111646-suite 复验 10/10，Python 另核对 8 个会话。5 秒 C++ 回放最大状态差 1.42e-14，Simulink 离线观测最大差 0。65 秒仿真 32500 步，performance.json 的拍间墙钟时间为 39.107 秒，rt_verification_summary.json 的 sim 调用总耗时为 40.30 秒。2 秒限速实测 2.028 秒。断包后 A/B/C 确认计数为 5/5/4，动力学只推进 4 步。命令窗口的回放名称同样使用 multibody。
- python scripts/run.py suite --plant flexible 在 111926-flexible-suite 通过 7/7。65 秒完成 32500 步，拍间耗时 37.928 秒。2 秒限速实测 1.999 秒。将 MATLAB 导出的数值会话号按整数与 Python JSON 键逐个核对，三板提交和退出记录与 flexible.json 一致，回放终态最大差与 5 秒 Simulink 离线观测最大差均为 0。异常会话只推进 4 步，复位会话完成 20 步。
- 交付检查通过。核对 74 个本地链接、主工作树和 HITL 分支、git diff --check、空暂存区及忽略规则，构建、临时目录和 runs 均不随源码提交。未新建 worktree、提交、上传、接入台架、修改原 Tony 及其依赖库。本次目录和构建调整未调用 PlatformIO。实际迁移至另一台物理电脑、硬件 I/O 及实板运行仍未验证。

</details>

<details>
<summary>初次迁移与阶段 1 至 7</summary>

2026-12-15 开始。执行 git worktree list --porcelain、rev-parse --show-toplevel、branch --show-current、rev-parse HEAD、status --short --branch --untracked-files=all。首工作树 CoFly-Autopilot，HITL，3b38f89de5e2ce24a3f762d8e7fb3fa338e07f5e。开始仅 迁移与验收提示词 未跟踪。未操作 chapter5。以下默认在 tools/teensy_hitl 执行。首轮仅使用本机回环，实板检查见后续记录。

### 1　原模型
已读交付包 AGENTS、入口、两份构建脚本及测试。initHIL 显式 script/loopback，但初始化默认、生成器和回归恢复逻辑仍指定 bench。遵循本次约束，限定测试目标并取消回写台架。基线先保留协议。Python 3.13.5，MATLAB R2025b。

- python scripts/run.py build。首次在沙箱遇到 MATLAB PrefdirNotWritable 和许可服务 5202。改用单独批准的批处理，TEMP、TMP、MATLAB_PREFDIR、缓存及代码生成定向 runs。R2025b Update 5，C 与 C++ 均选中 C:\ProgramData\MATLAB\SupportPackages\R2025b\3P.instrset\mingw_w64.instrset，MinGW 8.1.0。runs/20261215-210931-build/matlab.log 编译全部 3 个 MEX。
- python scripts/run.py short。未改协议 runs/20261215-211029-short/ 的 trace.mat、mock_loopback.json、matlab.log，SID 284080778，三板均 2500，推进 2500，均值 0.9884 ms。which -all 均为当前 build。原 .slx 存储 bench，运行时查 4 个块均为 127.0.0.1:24550 与 .2/.3/.4:24551，关闭后重新初始化复核。
- 仅删参数表指纹比对及生成、展示。HELLO_ACK 64 字节，+16..19 新发零、接收忽略。python scripts/run.py recheck 首次 runs/20261215-211157-recheck 启动日志为空，定向终止该进程。发现用户 startup.m 加载 OneDrive 库及工具包，在新运行目录提供独立 startup.m，随后日志出现 CoFly isolated startup。runs/20261215-211456-recheck/ SID 351221650，2500/2500，1.4288 ms。
- python verification/native.py 实测 PC 接收 23/23，附加 UART 收发证据、摘要、输出许可、退出分支断言通过。固件协议与 Python 互读 17/17，含重复 PREPARE、RUN、COMMIT，复位、超时、IMU 六个偏置和型号、PWM 正逆映射与时钟。后端替身只计数，不执行飞控。

- python scripts/run.py suite（recheck 自动另起服务，part1 后 part2）。runs/20261215-211611-suite/rt_verification_summary.json 与 mock_loopback.json，原 10/10 通过。401 离线样本、RC 编译与映射、SID 351153654 的 A 板 CH1 从 0 到 0.0625、65 s 32500 拍 52.66 s、连续会话 780120549→2181311154、限速 1.998 s、制导占位、250 拍字节零差异。77777 在 step 4 三次缺 C（位 4），Completed=PlantSteps=FailingStep=4，Aborted=7 表示 A/B/C 三节点均确认结束，正常停机也有此掩码。预设 PWM 与指令无关。进入阶段 2。

### 2　飞控
git show 528c840b、git diff 528c840b HEAD 及逐文件比对。合并 CAL_STATUS 冲突保留 HEAD 校准流程，HITL 排除，其他变更见迁移表。默认 pio.exe 仅在用户 penv，Core 6.2.0。初次沙箱内 platforms.lock 被拒（runs/20261215-211836-pio），重新申请使用本机默认配置。为离线解析给新环境预置了同仓 .pio/libdeps/teensy41 本地第三方库目录副本，未修改用户全局安装。

- python scripts/firmware.py。从 runs/20261215-211851-pio 的普通/调试成功日志、HIL 失败日志定位 BuildSources 未继承 SPI/QNEthernet，改用专属 build_src_filter 后 runs/20261215-212152-pio 两个 HITL 均成功。平台 teensy 5.0.0，framework 1.159.0，%USERPROFILE%\.platformio\packages\toolchain-gccarmnoneeabi-teensy\bin\arm-none-eabi-g++.exe 11.3.1。调试 RAM1 只余 2784 B，小于日志临时行，移到 DMAMEM，低频配置处理放 FLASHMEM。将 Servo 实现完全排出 HITL，追加复编和 nm 检查。
- python verification/native.py 追加真实 hil_output、actuator_output 转换及锁定测试通过。替身只提供混控输入和命令链对象，未运行 runControlCycle 内部算法。帧角量 SI ×1000、控制量 ×4096。python scripts/run.py suite 再次 10/10，runs/20261215-211941-suite/rt_verification_summary.json。进入地面站验证。

- runs/20261215-212412-pio 四环境 SUCCESS，nm -C 实测普通与调试 0 个 HITL 符号，hil3 59、hil3_debug 66。调试 RAM1 仍只有 2784 B，进一步把调试会话调度及入口放 Flash，再测。

### 3　地面站
- 已对照旧 hil_station、launch_hil、start_hil，当前 main、parameter_view、serial_worker、协议与固件 CAPS。增加 --hitl 和 scripts/station.py，内存测试替换了枚举与打开。仓库根执行 tools/ground_station/.venv/Scripts/python.exe tools/teensy_hitl/verification/station.py，Python pyserial 3.5、Tk 8.6。runs/20261215-212625-station 和调整 USB 预设后 runs/20261215-212659-station 各 2/2。真实隐藏 Tk 窗口切页、点击连接/识别/读取/发送、旧新 INFO 分包、非 HIL 设备断开、配置期读、运行禁写、重连旧事件丢弃和日志分离。普通 SD / 校准入口存在，未做硬件收发、持久化或校准。进入阶段 4。

### 4　工程入口
- README 在本目录执行 python scripts/run.py all。runs/20261215-212730-build 三 MEX、脚本/RC/标定模型生成通过，两实时模型代数环 0。检查两个 SLX 的 XML，实际本地绑定及三个发送目标为 127.0.0.1 至 .4。接收块 remoteURL 的 0.0.0.0 仅用作多来源过滤通配值，localURL 为 127.0.0.1。runs/20261215-212940-short，SID 182886964，2500 步，1.4480 ms。runs/20261215-213056-suite/rt_verification_summary.json，10/10。原 5 秒均值 1.445 ms。无交付包路径依赖。python scripts/firmware.py 4/4，runs/20261215-212736-pio，HIL 调试 RAM1 余 35552 B。上阶段地面站命令 2/2，runs/20261215-212939-station。python verification/native.py 两组 17/17、23/23。git check-ignore -v 核实模型、joint_cy.mat、验证源码无命中。进入阶段 5。

### 5　独立开环基准
- Python scripts/isolate.py 加提示词 Tony 绝对路径。先核对实际路径、无链接，再用独立字节流复制 18 文件，SHA-256、大小和源 mtime_ns 在 runs/tony_inputs/manifest.json，压缩包 178 个成员逐字节校验见 library.json。仅在副本解压。阅读原入口默认 InitTony5，实际 3/5 初始化物理段相同，仅构型函数不同。控制初始化之后的任何代码不执行。独立 MATLAB 从 runs 启动，未加载用户 startup.m，路径排除 OneDrive。
- verification/tolerance.json 在 C++ 对照前固定，以状态 1e-8、导数 2e-5（2 ms 差分放大）等绝对限值加相对项，近零分母 1e-9。原 1e-5 判据作用于时域初值 f+df，配平求解的质量归一化残差另存，不能混为一项。

- python scripts/run.py reference，runs/20261215-213311-reference/。四组 3/5 机 × 5/2 ms，六种物理输入各 40 ms，48+120+48+120=336 次非线性步进及 4 次复位通过。init3/5.mat、case3/5.bin、ref{3,5}_{2,5}.bin，均为数值。原件复核 18/18、库 178/178。3 机 31 节点 552 状态，5 机 51 节点 912 状态。配平归一化残差无穷范数分别 3.36e-5、1.57e-5，时域初值 1.67e-13、1.58e-15。7 机缺全部 28 片，按原断言报缺。which -all、模型文件、空顶层回调、13 个 SimLib resolved 链接在 matlab.log，载入未设 System object 四项默认值有警告，不仿真控制模型。进入阶段 6。

### 6　C++ 对象
- python verification/tony.py runs/20261215-213311-reference build/native.exe。首次 runs/20261215-214313-native/errors.json 三机 40 ms 静风 J(1,368) 期望 1.1604e-5，误算 -2.3206e-5。欧拉角变化率到角速度应使用逆向关系，改用解析矩阵。相同输入重编 runs/20261215-214333-native 四组 336 步、24 对完整 J/D 均通过。保留原输入和失败报告。
- 从零生成几何、截面，检查数值表，自零内力开始独立求配平。runs/20261215-214518-native/errors.json 三机 4 次、五机 5 次 Newton，残差 2.06e-13 / 1.72e-15，初态与 MATLAB 最大差 2.26e-10 / 2.78e-10。全量复测通过。通用 6×6 带主元分块 LU，不使用正定假设。归一化线性残差 <1e-15，工作区按树预分配。

- runs/20261215-214618-reference 追加导出风场和投影，case 文件逐字节相同。python verification/tony.py runs/20261215-214618-reference，Windows 曾因验证头文件大小写同名导致编译失败，改名 channelTest.h。runs/20261215-215041-native 下 errors.json、ref*.log、*.csv。13 个算子（含 4×2 稀疏收缩）最大绝对误差 5.56e-17，风场 6 组内外点和所有风轨迹、左右除、奇异拒绝、迭代上限、复位与两实例均通过。分别 25 次分解求解取中位，稠密 / SparseLU / 分块 LU 为三机 6.718/0.429/0.0498 ms，五机 26.714/0.877/0.083 ms。每组 3 次预热，残差核验。
- python scripts/run.py tonybuild 和 python scripts/run.py verify --reference runs/20261215-214618-reference。runs/20261215-214902-tonybuild 本机 MinGW 8.1 编译两 MEX，runs/20261215-215027-verify 336/336。进入阶段 7。

### 7　双对象回环
- 沿用旧协议、九轮 UDP 子系统和 Python 服务。15 通道 × 正负扰动、重复提交、单位延迟、三机节点角量和相对空速断言已随上一条 native 用例实测。该历史版本接口的 1500 μs 配平和每 μs 0.01 N 为可配置仿真假设，方向舵不参与。

- 首轮 python scripts/run.py short --plant tony，runs/20261215-215254-tony-short 2500 次，随后 suite --plant tony 的 runs/20261215-215355-tony-suite 7/7 会话，65 s 为 1.405 倍，2 s 限速为 1.000 倍。故障时只积分 4 次，所有回放末状态差为零。加入独立 Simulink 离线重放与 LastPreparedWire。runs/20261215-215820-tony-short 再跑 2500 次，离线重放 21 量完全一致。
- 8DOF 新增验证用 aircraft3_replay.cpp，按实际虚拟 PWM 重建载荷链并调用原 mb::rhs 和 RK4。runs/20261215-215642-short 首次回放偏差 222.918，runs/20261215-215801-inspect 对比发现初值和 PWM 相同、首拍角速即分歧，后续诊断脚本未加载私有函数。排查 C++ 逐机六分量载荷的起始索引应为 6*i，已修复。未改 SLX 物理计算或验收阈值。
- 保存先前构建到 runs/20261215-preflight-build，空 build 开始 python scripts/run.py all --plant aircraft3，runs/20261215-215927-build 全 5 个 MEX、三份模型、零代数环。runs/20261215-220144-short SID 183373684 2500/2500。runs/20261215-220257-suite 10/10，8 个 SID 与 Python 计数一致。65 s 净墙钟 31.665 s，限速 1.9974 s。5 s 全状态与 C++ 差 1.43e-14 以内，离线 Simulink 观测差 0，缺 C 时有效末拍观测与 C++ 差 6.67e-16 以内。见 aircraft3.json、performance.json、rt_verification_summary.json、replay.mat 与 simulink-replay.mat。额外增加入口的会话一致性检查，独立重读上述本次结果通过。
- python scripts/firmware.py 最终四环境全部成功 runs/20261215-220001-pio。普通及调试无 HITL 符号。地面站同阶段 3 命令，runs/20261215-220003-station 两种窗口通过。python verification/native.py 17+23 通过。python scripts/isolate.py 加 Tony 路径重验 18 原件和 178 个成员通过。

- python scripts/run.py all --plant tony 从源码重编，runs/20261215-220447-tonybuild、20261215-220542-tony-short（SID 16075460）、20261215-220625-tony-suite/tony.json。7/7 通过，实际提交序列逐项核对。32500 拍墙钟 29.7466 s，1 倍限速 1.9987 s，77777 严格停在第 4 步，末状态和故障前观测差 0，下一会话重置成功。入口自动核对服务与 MATLAB 的 SID、步数、3 次缺包和退出节点。python scripts/run.py verify --reference runs/20261215-214618-reference，重新构建后 runs/20261215-220737-verify 336/336。两套 all 均退出 0。
- 最终检查。主工作树、HITL、HEAD 与开始一致。git diff --check 退出 0，git status --short --branch --untracked-files=all 和 git check-ignore -v -z --stdin 覆盖 HITL 目录 679 个候选文件，含用户提示词、模型、验证源码、依赖许可、joint_cy.mat 及 case3/5.bin，均可跟踪。build、runs、临时缓存不列入源码。地面站另有新增 hil_station.py。复核两个 SLX 的绑定和目标、Markdown 本地链接、Python 源码编译及 输入文件校验清单。最后再次比对 Tony 原件 18/18 和依赖 178/178，未写回原址。未切换分支、另建工作树、暂存、提交或推送。
- 本机 7 个阶段执行完毕。当前没有未解决的回环或同步长数值断言失败。实板与真实控制闭环未运行，七机缺气动数据。65 s 超 2 ms 比例依次为 0.0369% 和 0.0185%，未达到硬实时保证。汇总见[验收总表](#验收总表)、[数值验收](#数值验收)与[Tony 教程](#柔性模型)。

</details>

## 迁移与验收提示词

以下保留原七阶段任务的背景、验收标准和复核方法，文档路径已更新。示例中的旧机型名、固件环境、目录约定和版本校验策略用于追溯。现行配置见[切换对象和机数](#切换对象和机数)、[板端源码和专用库](#板端源码和专用库)与[锁步通信](#锁步通信)。

<details>
<summary>展开公共约束、阶段 1 至 7 和复核提示词</summary>

在 Codex 中打开 `C:\Users\Chen\Documents\GitHub\CoFly-Autopilot`。选择下面一个入口发送即可。全文的公共约束适用于每个阶段。阶段编号可以单独引用，换会话时仍请让 Codex 读取这个文件。

### 一次执行全部工作

```text
请在 C:\Users\Chen\Documents\GitHub\CoFly-Autopilot 的主工作树、当前 HITL 分支中，先完整阅读 tools/teensy_hitl/README.md 中的「迁移与验收提示词」。执行其中的公共约束和阶段 1 至 7。直接修改代码，在本机编译、运行、排错、复测并交付中文教程。只在本机用 Python loopback 模拟 A/B/C 三块板。

先验证旧模型，再迁移当前飞控和地面站，最后接入 Tony 非线性被控对象。每阶段记录本次实测证据后继续。遇到失败，保留复现用例，查清原因并修复。依赖受阻时继续可独立完成的工作。不得把旧报告、模拟板预设输出或未执行的测试当作本次验证结果。不要新建工作树、切分支、提交或推送。
```

### 分阶段执行或中断后继续

```text
在 C:\Users\Chen\Documents\GitHub\CoFly-Autopilot 主工作树的 HITL 分支中，完整阅读 tools/teensy_hitl/README.md 中的「迁移与验收提示词」和已有的实施记录。核对当前源码、Git 差异和测试证据，按公共约束执行第一个尚未通过验收的阶段。保留已经通过的工作，修复失败并重测。本次只完成该阶段，最后给我复现命令、结果及下一阶段编号。
```

指定某个阶段时，把“第一个尚未通过验收的阶段”改成对应编号，例如“阶段 5”。下文各阶段也可在同一会话中分别发送。

### 公共约束

**工作位置和文件权限**

| 代号 | 路径 | 用途 |
| --- | --- | --- |
| CoFly | `C:\Users\Chen\Documents\GitHub\CoFly-Autopilot` | 唯一开发位置，使用现有主工作树的 `HITL` 分支 |
| 交付包 | `C:\Users\Chen\Documents\GitHub\HIL\20261214_CoFly_HIL3_RealTime_v1` | 原版模型、协议、固件、地面站和回归用例的只读来源 |
| Tony | `C:\Users\Chen\OneDrive\Studies\Papers\doctoral thesis\Scripts\Chapter5 Control\material\TonyAircraftReality` | 严格只读，含源码、模型、数据、压缩包及依赖的所有库 |
| HITL 目录 | `CoFly\tools\teensy_hitl` | 存放 HITL 专用源码、主机程序、模型、测试、脚本、教程和本次运行产物 |
| 地面站 | `CoFly\tools\ground_station` | 在现有程序中增加 HITL 支持，保留普通模式 |

1. 开始先执行 `git worktree list --porcelain`、`git rev-parse --show-toplevel`、`git branch --show-current`、`git rev-parse HEAD` 和 `git status --short --branch`。核对第一个工作树、当前根目录和分支。禁止另建 worktree、克隆替代仓库、切分支或在 `chapter5` 等其他工作树操作。保留用户改动，不执行 reset、clean、stash 或覆盖式恢复。若路径或分支与要求冲突，暂停相关写入并说明。
2. 先读交付包的 `AGENTS.md`、入口、构建和测试源码。按本文移除参数 fp 校验、使用本机工具链和 loopback。核对源码与旧说明的差异，保留其他有效协议约束。只迁入需要的源码、模型、参数、数据和许可声明。不要带入旧工具链、Python 环境、缓存、历史日志、预编译 MEX 或 HEX 作为新工程依赖。
3. Tony 及其依赖库一律禁止写入，连自动保存、解压、缓存、构建、日志、结果、时间戳和属性也不得主动改动。先核对链接实际指向。只读获取必要文件，在 HITL 目录下制作独立物理副本，禁止用硬链接或目录联接指向原件。库副本也保持原样，验证脚本单独写。MATLAB 从隔离目录启动，只加载副本，把工作目录、临时目录、Simulink 缓存和代码生成路径定向到本次工作目录。禁止在原址运行入口或保存模型。记录源文件清单和哈希，结束复核。
4. 无实物阶段只允许 127.0.0.0/8 回环通信和离线测试。不连接台架、不枚举或打开真实串口、不烧录、不驱动真实作动器。使用独立 MATLAB 会话，避免旧测试里的 `bdclose('all')` 关闭用户模型。清理时只结束本次创建的进程，保留其他会话和工具配置。
5. 每阶段把改动、执行命令和工作目录、工具版本、实际通过数、失败原因、报告相对路径及下一步写到 `tools/teensy_hitl/README.md` 的「实施记录」。区分“通过、失败、阻塞、未运行”。首轮开始前记录已有变更，后续不要把本提示词或用户改动当成待清理文件。不要擅自改测试期望或放宽误差阈值。

### 阶段 1　建立本机基线，移除参数 fp 校验

请先把交付包中原三机 8DOF 模型、初始化、接口、协议、MEX 源码、模型生成脚本和测试的最小完整依赖放入 HITL 目录。先使原模型可复现，再做大规模目录调整。此阶段无需飞控板，也不依赖固件先编译成功。

- 核对 `initHIL.m`、`interfaces/coflyRtConfig.m`、`initialization/coflyRtInitWorkspace.m` 和 `tests/buildRtModels.m`。当前脚本已经设为 `loopback`，旧 README 和测试恢复逻辑仍涉及 `bench`。无板入口显式设 `ControlSource='script'`、`TargetEndpoint='loopback'`。检查实际生效的 PC 端点 `127.0.0.1:24550` 和 A/B/C 端点 `127.0.0.2/.3/.4:24551`。保留正式模型的台架配置能力，测试期间使用隔离副本或运行时覆盖，结束后验证再次启动仍走回环。
- 优先用本机 MATLAB 及其已配置的 C/C++ MEX 编译器从源码构建 `cofly_rt_lockstep_sfun`、`multibody_sfun`、`multibody_mex`。用 `which -all` 和实际路径确认加载本次构建结果。先留一组未改协议的短回环基线。若基线本身失败，记录原始错误并继续排查。
- 第一项功能修改只删除 `source/protocol/runtime/cofly_rt_lockstep_sfun.c` 的 `profile_ok()` 中按板号比对固定参数指纹的逻辑及硬编码表。同步处理 Python 的 `PROFILES`、固件 `hilParameterFingerprint()`、`HIL INFO`、地面站和文档。优先保留 HELLO_ACK 64 字节载荷布局，偏移 16 的 4 字节设为保留位，新发送方填零，接收方忽略，兼容旧发送方的任意值。删除无用的参数 fp 计算和显示。禁止用固定返回成功或伪造旧指纹代替删除校验。
- 保留 CRC、PREPARE 摘要、UART 收发一致性、IMU 标定完整性、节点身份、版本、Schema、就绪状态、步长、PWM 范围、虚拟输出许可、超时和终止逻辑。逐项加入测试，证明同一有效帧只改变参数 fp 并重算 CRC 后仍通过，错误板号、错误 Schema、损坏 CRC 或非法 PWM 仍被拒绝。
- 重编译后先跑 5 秒，再跑原套件。以下命令相对交付包原始目录结构，迁入后同步更新路径。先启动 Python 并等待 READY，再在独立 MATLAB 会话中跑两段测试。短测与完整套件分别启动模拟服务，避免会话数相互影响。

```powershell
python .\tests\mock_three_boards_rt.py --output .\runs\mock_loopback.json --max-sessions 8 --fault-session 77777 --fault-step 4 --timeout 240
```

```matlab
addpath(fullfile(pwd,'tests'))
runRtVerificationSuite('part1')
runRtVerificationSuite('part2')
```

**验收**　每次使用新目录或核验本次会话号，防止误读旧 MAT/JSON。5 秒在 2 ms 步长下提交和推进各 2500 次。核对原 10 项，包括 65 秒、连续会话、实时节拍、原始帧和故障注入。会话 77777 在 step=4 缺 C 板回复时，应有 `Completed=PlantSteps=4`、`FailingStep=4`、`Aborted=7`。解释退出掩码和故障原因。Python 的 `pwm(board, step)` 输出是预设序列，只能据此确认协议、调度和对象链路。单独列出尚未验证的板端行为。

### 阶段 2　在当前飞控上迁移 HITL，使用本机默认 Teensy 工具链

请在 CoFly 主工作树完成增量迁移。交付包 `firmware/src/hil` 注释指向候选基线 `528c840b04296e903bf9f42cbf5d01fbae19a33c`。先用 `git show`、`git diff` 和文件内容核实来源，区分基线到交付包的改动与基线到当前 HEAD 的演进。无需检出历史版本。输出按文件列出的迁移对照表，注明移植、沿用、适配和舍弃的原因。

1. 仿照 `tools/teensy_debug` 的组织和 PlatformIO 接入方式，将 HITL 专用的协议、虚拟时钟、传感器适配、会话状态、板间通信钩子、虚拟输出、构建脚本和专属依赖放到 `tools/teensy_hitl`。用专属环境加载目录外源码，普通环境不编译、链接这些文件。根 `platformio.ini` 和公共 `src` 仅保留必要的环境声明与最小接入点，逐处解释原因。不得复制整套旧 `firmware/src`、旧控制器或第二份飞控工程。
2. 逐项比对 `main.cpp`、传感器、机间通信、参数服务、日志、人机接口、地面站服务。复用当前控制周期、参数注册表、机号与混控。检查新会话复位、重复帧幂等、2 ms 逻辑时钟、9 轮锁步及全部提交后才推进对象。核对线上 deg、deg/s，内部 rad、rad/s，机间定点编码、通道次序与 PWM 单位。核对姿态符号和四元数顺序。HITL 只生成虚拟输出。
3. 基于现有 `teensy41` 增加三机 HITL 环境，可沿用 `teensy41_hil3` 名称和 `COFLY_BUILD_HIL=1`、`COFLY_AIRCRAFT_COUNT=3`。检查交付包的 HITL 调试环境，保留其必要功能。默认环境仍为 `teensy41`，保留 `teensy41_debug`。按需引入 QNEthernet，限定在 HITL 环境内。
4. 继承当前 `platform = teensy` 和用户默认 PlatformIO 配置。优先查 `pio` 或 `platformio`，再查 `%USERPROFILE%\.platformio\penv\Scripts\pio.exe`。不要沿用交付包锁定的 `teensy@5.1.0`、复制工具链、创建 `_work\pio_core`、映射临时盘符或重设 `PLATFORMIO_CORE_DIR`。不要更改用户全局安装。报告实际解析的 Core、平台、编译器路径和版本。PC 侧 MEX 仍用主机编译器。
5. 用本机默认工具链分别构建普通、调试和 HITL 环境。对可脱离硬件的编解码、会话状态、控制周期适配和通道转换写主机端测试。用 C/C++ 与 Python 互读同一组测试帧，验证真实固件协议与模拟服务一致。实际执行到的固件代码和仅编译的部分分列报告。

**验收**　提供各环境构建结果、普通环境无 HITL 依赖的证据、主机端测试及阶段 1 回归。若当前版本有其他参数不兼容，定位并列出，不能继续删校验来掩盖问题。

### 阶段 3　把 HITL 功能并入现有地面站

请对照交付包 `firmware/tools/ground_station`、历史基线和当前 `tools/ground_station`。重点读 `hil_station.py`、`launch_hil.py`、`start_hil.*`、`main.py`、串口收发和固件端的能力声明，整理实际功能差异。

- 复用当前窗口、协议、参数页和连接管理，增加清楚的 HITL 入口。地面站的公共界面和对接修改留在现有目录，独立的 HITL 启动和测试工具放在 `tools/teensy_hitl`。避免复制一份过期 GUI。保留普通模式、现有 SD 文件功能、校准流程及用户设置，两个模式的日志与设置分离。
- 适配身份、机数、就绪、会话阶段、配置期与运行期权限、监视及日志。新界面去掉参数 fp 依赖和提示，兼容有或没有 `fp=` 的旧新状态行。禁止把占位数据标成真实传感器读数，禁止在运行期写参数或触发真实解锁。
- 旧地面站使用 USB 串口，Python 三板模拟服务使用 UDP。使用模拟串口、录制报文或可注入的传输层测试地面站，覆盖分包、断线重连、未识别设备、状态切换和操作权限。不要让两个进程争抢 UDP 端口。

**验收**　分别启动并检查普通和 HITL 两种模式，给出可重复运行的无板测试和结果。明确哪些经过实际 GUI 操作，哪些通过模拟传输验证，哪些仍需实板。

### 阶段 4　整理工程并写出新手能复现的第一条完整流程

请根据已经验证的依赖关系整理文件。以一个入口启动原模型回环。下面是推荐布局，允许按实际构建需求调整。保留本提示词路径，后续阶段沿用统一入口。

```text
tools/teensy_hitl/
  README.md                 使用教程、协议、迁移对照和验收记录
  scripts/                  构建、启动、停止、验证
  firmware/                 飞控端专用源码与构建接入
  host/                     MATLAB 初始化、Simulink、UDP 协议和通用接口
  mock/                     Python 三板模拟与故障注入
  plants/
    aircraft3/              原三机 8DOF 被控对象
    tony/                   Tony 非线性被控对象及其适配层
  verification/             单元测试、回归、数值对照和性能测试
  build/                    本机构建产物，忽略
  runs/                     每次运行独立的日志、缓存、报告，忽略
```

- 提供一键构建、运行、验证命令，默认原模型、脚本输入、loopback。入口自动定位根目录、检查依赖与端口、等待 READY、处理超时和退出、保存结果。保留单独启动 Python 和 MATLAB 的教学方式。不得要求使用者编辑绝对路径、手改 IP 或启动旧交付包。将 `.slx` 的可重复生成逻辑与模型同步维护。
- 更新所有相对路径、MATLAB 搜索路径、模型回调、编译脚本和文档链接。CoFly 根 `.gitignore` 已忽略 `tests/`，使用 `verification/` 或精确例外规则，用 `git check-ignore -v` 和 `git status --untracked-files=all` 核实测试、模型和所需数据能进入版本管理。不要加入整个旧工程或无关二进制。
- README 从“第一次看到 5 秒结果”写起，附成功标志、日志位置、停止方法和失败排查。用一张时序图和真实函数路径讲清一拍内状态、协议、三块板、虚拟 PWM、对象推进的先后。给出新手练习，例如修改阶跃、检查 A 板收到的指令、注入断包并读懂日志。说明模拟 PWM 与指令无控制关系。
- 教程中列出目录导航、按顺序阅读的文件、如何切换对象、如何新增对象、普通和 HITL 地面站差异，以及未来实板验证清单。实板内容明确标注未实测。

**验收**　从新建的空输出目录、独立进程按 README 实际执行，验证不依赖旧路径或历史缓存。重跑原 10 项、固件构建和地面站回归。将逐步命令和观察结果写入实施记录。

### 阶段 5　提取 Tony 纯被控对象，建立 MATLAB 数值基准

请先执行公共约束中的源文件保护和隔离。只读分析 `run_TonyAircraft.m`、`TonyFlight.slx`、`Misc/SimLib.slx`、`cases`、`Initialization` 和 `Misc/MatlabLibraries.zip` 中实际调用的库。禁止直接在 OneDrive 工程运行。用 `which -all`、模型回调和库链接解析结果证明执行路径指向隔离副本。记录本次使用的输入数据版本。

1. 原入口默认 `InitTony5`。为三板优先选真实的 `InitTony3`，保留原五机构型的离线数值对照和可配置能力。不要截取五机的三个节点冒充三机。七机若缺片条数据，应明确报缺并保留配置入口，禁止填造气动系数。
2. 根据调用图划分物理对象与控制系统。保留几何、材料、有限元、投影、配平、初始状态、非线性本征梁动力学、气动、推进、重力、风场、物理载荷、必要的物理执行机构和观测输出。排除指令生成、控制增益、PID、滑模、制导、控制分配、主动减载、舵面补偿和线性替代对象。逐项核对 `Params` 和 Simulink 中混放的物理量，按用途提取。配平所需的数值求解属于对象初始化。不要把控制策略作为接口转换引入。
3. 追踪 `TonyAircraft3/5 → TonyAircraft → SimpleFEM → Projection → TonyFastProjection`、`Trim_Flight_Mode_Lnm`、`All_Euler_Lnm.Calculate`、`TonyRealStep → GeneralizedAlphaIterator`。核对 `Intrinsic_Lnm`、`AttitudePosition`、`FollowerForce`、`StaticForce`、`WindInput`、`AeroPatilNode`、`Engine` 的真实调用关系。记录 `q1、q2、attitude、r` 与对应导数、历史状态、坐标系、索引、节点、舵面和推力的维度、单位与排列。
4. 在验证目录写独立的开环基准脚本，给对象直接施加确定的物理输入。覆盖静风配平、单个舵面正负扰动、单机推力变化、非对称载荷、风场和连续运行后复位。原始采样周期从 `cases/TonyAircraft.m` 获取，当前为 5 ms。另建使用 2 ms 的同算法独立参考，保留 5 ms 结果。不要用含原控制器的闭环轨迹直接判定开环等价。
5. 在比较 C++ 前按量纲和参考求解容差固定误差阈值、相对误差近零处理及失败条件。保存几何与矩阵摘要、配平残差、初值、残差与雅可比、单步及多步的状态和导数、各节点观测与载荷。记录时间对齐方式和输入保持方式。用纯数值文件和可重建脚本保存基准，避免依赖 MATLAB 对象反序列化。

**验收**　给出 MATLAB 文件和类到目标 C++ 模块的逐项映射、被排除的控制代码清单、可复跑的纯对象基准和原件复核结果。明确对象输入边界与初始配平的关系。

### 阶段 6　保持原有层次移植 C++，先验证数值再优化

请在 `plants/tony` 内完成可独立编译运行的 C++ 非线性对象。尽量逐文件保留 `cases`、`Initialization`、`FiniteElement`、`Formula`、`Terms`、`Function`、`Solver`、`Iterator` 等原有目录和命名，保持有实际作用的类继承、组合关系、数据流和调用顺序。以对应的头文件与实现文件组织，给出 MATLAB 路径、类和方法到 C++ 符号的对照。必须调整的地方说明数值或性能理由。禁止用单个巨型函数、预录轨迹、线性化近似或 MATLAB 回调替代动力学。

- 分层实现几何与数据装载、有限元及投影、配平、方程项组装、残差与雅可比、广义 α 非线性步进、节点物理量恢复。先对齐双精度参考实现，保留状态和导数、迭代上限、收敛准则、风场插值与边界语义。原模型 `GeneralizedAlphaIterator` 的 `rho=0.3`，核对实际生效参数。不能照搬旧 8DOF 的 ode4。对 MATLAB 列主序、reshape、索引起点、矩阵左右除和转置编写小规模对照。
- 提供独立 C++ 测试程序、MATLAB MEX 数值接口和薄 Simulink S-Function 适配层，共用同一个 C++ 计算核心。对象可独立初始化、复位、观测、推进和报告不收敛。多个实例互不污染。运行时不读取 OneDrive，初始化用到的必要数据从本工程可重建，标明来源及单位。
- 先测分模块耗时，再按实际规模优化。核对 `TonyFastProjection` 和 `TonySparseTensor3` 对 `GAMMA1…4` 的稀疏收缩与两个轴的结果。对比定长小矩阵、稠密分块、稀疏存储和预计算索引。预分配工作区，避免每拍反复分配、展开高阶稠密张量、读文件或做跨语言调用。
- 根据矩阵形状、稀疏性、对称性、正定性及秩选用带主元 LU、QR、Cholesky 或相应稀疏求解器。一般线性求解不显式求逆。固定结构可复用符号分析，数值未变才能复用数值分解。验证解残差、病态处理、非线性迭代及失败路径。禁止静默降精度、截断模态、放松收敛阈值、复用过时雅可比或靠跳步达标。
- 用阶段 5 基准逐层比较，记录最大绝对误差、相对误差、RMS、最差时间点和分量。分别测试 5 ms 原算法与 2 ms 同步长对照，报告改变步长本身造成的差异。出错先定位首个分歧的方程项或迭代，保留回归样例。每项性能优化前后都重做数值验证。

**验收**　交付可以从源码构建的纯 C++ 对象、接口、数值报告和性能对照。报告 CPU、编译器、优化选项、线程数、样本数及预热方式。分开给出初始化、单步求解和最耗时模块的计时。任何尚留在 MATLAB 中的预处理须明确列出用途和迁移状态。

### 阶段 7　复用同一套三板回环，完成双模型验收

请将两套对象接进同一启动入口、同一 Python 三板服务、同一协议与日志流程。提供明确的模型选项，例如 `-Plant aircraft3` 和 `-Plant tony`，默认 `loopback`。保留对象各自内部状态与积分器，公共接口只交换需要的时钟、虚拟 PWM、观测及诊断信息。

1. **时间推进**　维持 HIL 逻辑拍 2 ms。优先验证 Tony 用 2 ms 广义 α 步进的准确性、收敛性与耗时。每拍只有三板全部提交才推进一次。Simulink 多次求输出、重发、重复 COMMIT、故障终止和复位都不得重复积分或污染下一会话。若确需多速率，明确输入保持、输出时间戳、因果延时和误差，另列验证。禁止把原始 5 ms 当成 2 ms 使用。
2. **输入映射**　核对 `aircraft3HilNominalPwm.m` 和当前固件实际顺序。HIL 按 A/B/C，每机五路，Tony 每机舵面顺序为左副翼、升降舵、右副翼，另收轴向推力。核实 A 中、B 左、C 右与 Tony 从左至右节点的对应关系，按几何验证。列出 PWM 中立点、配平偏置、符号、限幅、舵角单位、方向舵未建模时的处理。逐机逐通道单独扰动，验证不串机、不串舵面。
3. **推进与观测**　Tony 的轴向推力单位是 N。旧模型的归一化油门不能直接当牛顿使用。区分实测油门曲线、推力包线和有符号推力。若缺少可靠标定，提供独立的可配置仿真假设和直接物理输入测试，报告适用范围，不声称完成实物标定。用各机自身节点计算姿态、机体系角速率和相对空气速度，按协议输出 21 维观测。验证结构系、机体系与 NED、角度与弧度、风场和左右符号。不要强行把柔性对象压成 16 维或虚构铰链量。旧监视器和制导占位中依赖特定状态的部分要隔离或明确标为不适用。
4. **无板验证**　保留原模拟器确定性模式用于协议回归。若预设 PWM 不适合 Tony 配平，增加可选的配平与小幅扰动输入模式。用相同的实际输入记录离线回放，核对对象步数、输出和故障前最后有效状态。两模型分别做正常、连续重启、长时、故障注入和复位测试。物理对象等价、通信成功、飞控编译、真实控制器代码执行、实板验证分别下结论。
5. **性能与交付**　分别统计纯 C++ 对象、Simulink 调用和完整回环在关闭节拍限制后的均值、中位数、P95、P99、最大耗时、超过 2 ms 的比例、重传与失败次数。另测开启节拍限制的运行。给出仿真时长、墙钟时长、实时倍率和最差情况。若未达到 500 Hz 的时间预算，说明瓶颈和实测可达水平。保留正确的逻辑时间，不宣称达到硬实时。

**最终验收**　从干净输出目录按教程重新构建并执行。给出两条可复制的启动命令和一张总表，列出原 10 项、参数 fp 正反例、各固件环境、地面站、Tony 数值与性能、双模型回环、源目录和依赖保护核验。更新中文教程、结果路径与变更清单。核对 `git diff --check`、`git status`，确认新增文件未被意外忽略。清楚列出剩余问题、建模假设和必须等实板才能确认的项目。

### 可选的独立复核提示词

```text
请在 CoFly-Autopilot 主工作树的 HITL 分支，只读审查 tools/teensy_hitl/README.md 中的「迁移与验收提示词」所列目标的实现，允许在独立输出目录复跑无板测试。优先查旧二进制或旧日志误用、参数 fp 与通信摘要混删、普通环境被 HITL 依赖污染、把预设 PWM 当成真实控制闭环、Tony 源文件写入、控制律混入、5 ms 与 2 ms 混用、机号与舵面错位、推力单位错误和隐式积分重复推进。按严重性列出证据、文件与行号、最小复现方法及建议修复。没有证据时标为未验证。不要修改源码或切换工作树。
```

</details>

## 输入文件校验清单

下列 SHA-256 覆盖 Tony 的 18 个输入文件和 178 个依赖库成员。核对来源时，将独立副本的文件名和摘要逐行比对。日常仿真只需要已提供的数值表。

<details>
<summary>展开 196 条 SHA-256 记录</summary>

```text
c6de260ba2fddeeee60b2d42c7e77c8ea50576ff2c6503ae35e52a7d91456336  Initialization/InitTony3.m
32c57c94dab34312dfa6877bf82d9936f03fa6712768a818f87725b39be01ec4  Initialization/InitTony5.m
790a451906c2e19d9ceefef89dcfc4804703686665836449b88ae0cfbfb15d3e  Initialization/InitTony7.m
e0f150737653a9b57345bbf9d10400a9556fab15bfa0e5e3de707bc07bdada8b  Initialization/wind_grid.mat
8f6233cf2563f45b808c778cbcd1f43f9f47dbd22c69dd5955a0dfedf771dd25  Misc/MatlabLibraries.zip
1dc0951c055114c09e42eb7df0e496822f53f864a41281fb6a702934daa69b99  Misc/MatlabLibraries.zip!/Functions/BusGenerate.m
0f0596e3847dd387f391db35627025f73df0a58d7a08835db59771c75c7473e4  Misc/MatlabLibraries.zip!/Functions/HeliosFlightModelDistributed.m
cc3126122c2427d53d4dbaef17832d0b4431085e881aa1538b36e3c3395e2620  Misc/MatlabLibraries.zip!/Functions/InputGenerate.m
48626e7b1fb91eca7222a8f6a18e72d47de547866dcee336c06de68096eefd70  Misc/MatlabLibraries.zip!/Functions/OutputGenerate.m
5ee5a4ec40ea192a1232fcff76fbebea2ca52462e34f6101a220a2d33c35379d  Misc/MatlabLibraries.zip!/Functions/SimTemplateInit.m
1b249ca23d7542aec13ac4e77a9a369b6063a312b95fd9f6ab6332638f6efff4  Misc/MatlabLibraries.zip!/Functions/localCollectOutputs.m
f4c257bceb2fd2c27def7915f4a077d69e5ed7a985264c748d622ef332219af3  Misc/MatlabLibraries.zip!/Functions/localImportStruct.m
a5d652637a65351648c719269e264df6f50052e9e013b71b6194c5c1718547e9  Misc/MatlabLibraries.zip!/Functions/processFcn.m
4eb76f7657f6fcb1083eecdcf109b80569334a6da8308efa4b6d46f0e66b3e05  Misc/MatlabLibraries.zip!/Functions/timeseries_zoh.m
477cbde9e8a6f0fdedfcf9368753f8b055f16701ab61fd52fa6c4d6b3ae9b43d  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/derivest.m
c9f0edb7e626ce0b200ff34114b28f5e74a35c9af9da00b3b85d2374f18d39b6  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/directionaldiff.m
fae27f3fa79252e4c3274e26a9c31551f7e2f5f9c74c54dfb8bef4880989e67e  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/gradest.m
70ec5663310ca5a16fd1b17b74750ad025e56c22fe2341b7f3fe24f12d09dd24  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/hessdiag.m
70ad548fd81ae444df50c16327d3570ae44266892d90e80c334ec946df07d31d  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/hessian.m
26812d9364f2e86acee6b3284dce361201de13f44ea4be1b10dce804c2f8e8fd  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/DERIVESTsuite/jacobianest.m
292d6502ef4de08f870043863c8438d01a4e504b18662d58ae4ed3389dc5ad29  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Iterator/GeneralizedAlphaIterator.m
3aebeb559f5878301d573ce0cf6bd0bd7b7c0f3c7df11c3b54f20b4a091195ba  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Iterator/GeneralizedAlphaIterator2.m
f5fa083006c88a54b92f19ccc41a90630c4404d5207f0d9c85eafd9c3ddcc07e  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Iterator/ImplicitMidpointIterator.m
e16e05d01c903b5333c54338b2c18a5a77631c1d5c9a9c27873ab994872e87fe  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Iterator/Iterator.m
3a05495de6a45eb35451b0686337e6524eee82b00bc2370ea820996e27c9d012  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Iterator/NewtonRaphsonIterator.m
90d1f89f39adad6b0b350864960e2017821832fce67ff39b1e7bc5abedd3a35a  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/Propeller.m
236aa87d63dc2f6c2c153d48a8c93d6468813a0aa8654c59cc22b1541296af58  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/PropellerDensity.m
a7445e02606d0c608741061655bb8417a94e57ce65fc3dff3bc20ed065b1c814  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/PropellerPower.m
8c14d21409d6e9782d6f926dba7297e85f9fbb3f5f6e1aa8940cab44dc3ab110  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/PropellerTP.m
88644c0ebca406b9ae6705778a9f6167b000a2a10980bfb5a36aa526082db320  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/PropellerTV.m
050cd3d66295890eae2e18deafce9a14ae8597befd0dbf5517976b6fa5517738  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/createFit.m
20f8734b15f717cbfc02445c24c8c36b129ba8aa9720278a45ae9d1fd3a5a890  Misc/MatlabLibraries.zip!/IntrinsicTheory/external/Propeller/interactive_prop_efficiency.m
e8a247596a860bf03e7f47c258520eaac6508b524516857dd4d08d9dd388b912  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/AIRFOIL.m
e3918b6f0b2da96a3d44907cbdb4fdcd531978847e1d5c322dfdf52f5a89a1cb  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/BDFFEM.m
a571dd136b1f96587a9871303d86afc0a664eeb8553208331b4e51a40a138062  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/FEM.m
372a78b12dd8c05f9553ca32268e86446384a5f60ce96c10373777e1a84d02a6  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/GFEM.m
713d10bc581e71c12fd9e26e303b982ab41d29e8ea324bba1af6990bbac722e9  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/IFEM.m
14a8e816b67aeac0237c3b6e5ba1fb6e44134c9004f459cf5f4f87eba057e354  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/IntrinsicFEM.m
e949afc7ff4658338a11759c977f985b11f6cb1d51524f37233e899a58e6a596  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/NaturalFEM.m
7bcccb8b56f6e75af8160093dd89e2df6566422d084264b8dd0108e2aec73768  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/NaturalFEM_Damp.m
d1b4086ef6d7d0f9c052c9adb64d42936d2c3d9895ce57b78f84469e069be910  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/NaturalFEM_Prev.m
d1af93a10f29a9a7b40f9b8b3a87ed902a32492026e48abf8ea1aade786b8057  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/NodePhi.m
96b3584b2530dec362ad972af8529664898d49085181285f075f454491b71bca  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/PROP.m
96951ef91915152310cd6d270beba3b9f4a8dee5301183829eea65eb6c929ab6  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/Projection.m
d9aa6acb37c8b31736822166c93b079abbf1ff23985acbb821137f0aa7a9ae6b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/ProjectionQa.m
9f72c2d9f44fe465c37037f501589e25762f4d7f33eefa3c9d0bf6e731b56b9f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/Projection_Prev.m
468f2f1190c9710f1552b4eae6e9a831a675f57cacbdf727efc85fb689d13765  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/SECTION.m
ed3d13a3f085adea93ddca836666966c7bc91b0ac83e6515751ce2eff71ecbb5  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/SimpleFEM.m
c33ebe5216f45bc434f36e33b4c445211a707b289fccaefbfb735d18c78c39aa  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/FiniteElement/SimpleFEM_Prev.m
9e04febf72c1c0cd3ad068227a8d02581fdb467a198bf829d15847eeb9677750  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/All_Euler.m
37de15f80a9497dda250856371d8bf504713917896a585f222f6354df732b621  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/All_Euler_Clamped.m
b887803a87ea08eab233fab189b24e1fc73e8730e965cd34a2b00524da826c32  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/All_Euler_Lnm.m
b09525c129d6ba063f7dbe09d75527b305241d93b7e44e9b7b4e3d1df7ae0d9b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/All_Euler_Lnm_Baumgarte_Stabilization.m
6e4a884ebe335aec375b23d07d933589fbaed06de555de35e23586f312b5dbd9  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/FirstOrderDifferentialEquation.m
b42efc201e0a948c183c088b42dc41e41285ebb1e3455b5f48e16f16cc692f66  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Optimize_Flight.m
7cb64226aab1411c9366b1aace86df3842cc791aecb8e36b784cb13a332c534d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Optimize_Flight_Lnm.m
10eba56525503511370810c13ea88f852657eec12f3dd4c696af2661f3addffa  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Ref_Euler_Lnm.m
f2253f222bacadde9fab40f2692e8307962542d6a3ff461cfa2354b165b9cca6  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Ref_Euler_Lnm_Delta.m
df8e80d04fe136b82e11b8f26a0334b6c0db15bced3b05f15a672c83c12f1dab  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Ref_Euler_Lnm_Prev.m
ce2444a62a9f09516cee9069cfd29e333ea2ecd764339cd7817fa0f5876cc774  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Clamped.m
d53ef55750a5f490baa10b73bf9e9d7b16581d6c3ccb7ba99eeea8315ebf50fa  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Clamped_Lnm.m
15df6ad89c8dddec4d4219270f483cbb3629c88cd98bc99bc6ad6678e925f763  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Flight_Command.m
7a7a692a20a7db28f4000455424d0f765d5aaf215c7803b5474c521f89e9f417  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Flight_Command_Lnm.m
14cba5421be511124a9a2e2c15205c0d86e688933a9c2cd4b34850f511bfaf35  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Flight_Mode.m
522e95a1e9b7bb201d410539149ed557f62f41c09b47768c8266ebd157cc8703  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Formula/Trim_Flight_Mode_Lnm.m
38f179828cbee44000385fd44495cb91a2b6b7cc264da42b478770ab98f3f415  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/BuildObj.m
537d0875620555424bd556ad5dbe89401a00a214a3afe59675d851d9ceab8600  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/CalcViscosity.m
76bdbe769d4a6eb4a4b62ce0169e6dcab7029cd10bd2cf8d1d2eda6538abe795  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Calc_alpha_beta_Va.m
22336efb1633f8c39a07af2108f8f51429e042bb8abffb75f70fff4b6e8aecbe  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Calc_chi_gamma.m
7e40be7dc7808db93ef3c888290b4611cba791cffba11be4ba2202deca4392d9  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Calc_mu.m
7f5e988cb1922e21df007f0e9168e42eaeb16cc2136e7f0b366e81d5df96a206  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/CreateAnimation.m
3fdcfe47674db4a58d145a315936e9fee121e3d0019050ef14c5af785135ef5d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/CreateMP4FromFrames.m
ca2b95171812c0b6964047c1e87c10fe5e68211e962afc6447ec483d23332aec  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Cross_Product.m
68239b706ec97186dde08cc15041d5591a7aedf1c6624dea07881e6b4376b3fd  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/DeleteWaitbar.m
c2e8555adc5ce092e9a3e979e1394531c30601a3e9f63c61aaed8555a93cdef4  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Dm_b.m
c66674fd59a9c30719afb469dae51add0c458dd230e52c73bbeb1a90f037fa1d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Dm_f.m
4dd76bd869dc2b80127e5a7f2f32b6438156ce74f96e126a35a6d04072b19139  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/FigureStandardizer.m
7395e91c92f12199f8f548c0233958caeaef4cca053658c515605a155aca74e9  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/HessTrans.m
8b890be60f3e664ce87b29cd090db86e500c696ee58dde5d0c6b2201fb63fb65  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/HessX.m
355be7f897e91198687436ca8324bc4ee1a626dc04c837ff6209aecb125780ed  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Input_Timeseries.m
0665a13be45ddb11a7cdea5e24de6cbda6010d8a6e08db2f084489c4b59bc253  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Lab.m
1575fdd0022bd8362b6bb7b509b865652248e8d9227e0f0744aef9cc4cb1214f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Lgb.m
27bf5a3d5def1130e9645021532286a97ae89194c8be1499c3922d6226eb43ee  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Lkg.m
52adfee793955afd954b9967d603bc6d9af36e3c196b5934a9e6a5b2318a22bf  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/LoadObj.m
bd9e4fb69e4ad6a3085ffebe41edce9a722893b9575eb0a587be3daa1b2248e2  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/MagnifyOnFigure.m
b6472e47e69ffa591580b64d0e68d8581302c85e7021de7db21208c2cdfa6b10  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/ND_Matrix.m
86ed81213d890691a33be4e6af31531d78e252d454d4a1d997090db13a90786b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/NRGA.m
40b5f3030b63b31426517bc14f3146391f7c289b3ebbd05f445988b6abac63ce  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/NR_Matrix.m
6d556d1da2f639941eb59334a0bc09bd882d88a4ba0950c20223e74d484fd270  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/ProgressOutput.m
cd6a06bad96b381173c3c941ff504516eaf6cf7be1b531f7a59a14fc7d788713  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/PurifyAnoymousFunction.m
e6257ab033d809d075e8cf4e1205dc0841c85b968989f330bd526314c5d33ca8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Sutherland.m
80a8f9a198a56e470e5b39e035126697b12f997031cfe328c66183d232b07ddc  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/Tv_operator.m
ca6fafaa62c59980ba39ae9d464d06172556a1ff0545e917387edacbc6c466bd  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/absmax.m
684b84e56477e849cfe8a754c02ee6dee9616674d4fc50b4b1e3064187bf5362  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/addCustomLegend.m
1eb2dcfc15efb25382c7c8748b3f0e2dc4d00b857bcef99fb5a351004cd9fdd8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/align_Ylabels.m
02bde45885579f49b3b8dfcca0c2ab4a461b2529c86df3c8a2d5ab55b7a55b72  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/assemble_force_matrix.m
7cab5368bb71bac4b61d268ab0f1693910fd7be51e111dbd6f12a2360af053c1  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/atmosphere.m
b90f1e0b27e0b075835567b1f02223f6d2c4ac76bc148c06beac2deb64569160  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/batchExportFigs.m
8d75b8a75949973d373f7db3f85607cf798a06c074000b48030e916227443dbb  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/calc_CI_cm.m
a0056342ecefb8eb103cab35b37b00fe90c7e4eb909110c7993c2d455461cb0b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/calc_delta_Tr.m
e0394116280c875074f78fb93782f924a89afa824f2aac2098deb1fd30eb588f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/constrain.m
6ddc54278ad1bc620081a1734c607f765100920a2925f749c8590dac5381df4b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/derifun_spro.m
e2d011df7ad1d72ecfa51f7bc9cb5901c5e0a7c16409c0cb88e2329ba096c92c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/dot_combine.m
65ff744c63e6b470a10cb88cd8417b9728ab2aba232270702c824ae007d5812f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/eigreal.m
d98e6870d07ed398f39391c1018c8403de655f1c51e4682824c7613b1361bccd  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/eigsort.m
55c4cdbff9c852651b866eb8d5b3cb88c0844452777cfbb6733185d01dca6382  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/euler2rotm.m
178151b1f4a787d68786da2bdc6d777cfd2db0a75668908fafff181b5180ee27  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/global_velocity.m
3e849ba14279c0ba18267dff6cce227f9224c513d8ef97b50e150caa0f959350  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/global_velocity_second_order.m
2d8c7868345afe267fe83ad60a5885f193b8103f5b5e00a690c9913b90b514d5  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/gram_schmidt.m
357b89650ad428dfdbd3833296960b9153e9d70749cacb4733f5edaacd958642  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/index_diag.m
97ce2bfd5cbbb611308a1f328f8a1cf91bf83220858a727484c868893bd28da3  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/index_spec.m
f3dceb1a308ec50d9123bae9630ba4b3a7d6a939318bb273bec443f07ee0841a  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/linearInterpolate.m
9d6a9ab546a878be312dba37a811fb0ff23254cf48d139b8c97d38e857cab9a6  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/matrix_eye.m
c2c4fb359f41311daa3bb0f6a9ffa2658f9c99fdb77e11e4a26bf866e1bac389  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/modalsort.m
6b5cc47504c3002aa872f579cab73fa59e8de0f8dcdab1c70f50e018648862d6  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/odefunc_sp.m
f06fc71a78370b0663135414b4e05fa98a2595f30e4cab354549330709222ce3  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/output2sqp.m
e9a3571c6c6dca9b2f324b10dac1b9437aad70ade7a89d8ae4f6b8c63c8ec3a0  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/peters2dinflow.m
cfa312510661a8ccaa61804af8b2f76e62d5cd6c1ddd34bd9bbfb208d1dadb8f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/plt_movie.m
f1bc7b9d9049375d24eaafdaea01a7c3cd2e34954048b178bbdd00802b047be2  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/polyfit_click.m
581fef43cef3c8797fb590c716b1d147fab95b4f339fea0093ac433b6d8f86cc  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/polysyms.m
ce25b73932ed34fd5cd14e2b558acb7a8ca414f583fc716774130a5538c3dd0c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/residualfunc.m
0cc61572b3d59e96a0d1aa9dade27a18e347ab4dbf3eb72c395ab80c0fa855af  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/rk4residual.m
d1e31ef0435a85cc133d9b0abf5f27c4267dd6fbf86a96a483cc65e629e77996  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/rk4residualReduced.m
d6aaf30b63dd7046dd5ceeadf1be392debb9981053c2732de40e4eda8a495328  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/rotm2euler.m
09272e7c47836ada68e1b37fa515b3808f571347fee346c31f6dc7a3bebed60c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/skew.m
2957f71a0b4719c3e3aecda02cefba32b2fa595cf2025423a05d9a77da399da5  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/ternary.m
011b02e96831a2eb47ccacf0818a5103310863096c4251c43e3e0bea5af4f82e  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/visualizeColors.m
ed1a727e8a96162f3e588e0eda8fbd962b20607c165b71bd60c2873fa136474c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Function/wagner.m
4f8dbe45e1798f759a2a41acc98e4732174e3ac2c0f13092ceaaf6b5a95b68d9  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Backward_Euler_Appro.m
b74e452af4cbba8700009a8bdaaff82b532a5e1992750292bb6b4fb32b2dc062  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Central_Euler.m
20ff2cb455c53022c1ebcc176738bfb8fffec5d7dfa6ba5edc3f9f26796c2c33  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Central_Euler_Appro.m
a54ea2e7f5959cc9d64bbd2d2985223acead9b31dd6ca12008edab44a18bc363  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Central_Euler_Simulink.m
4404f5b6fd62ce58623ad2651eb5a6135352f659102dd1387446d49198bdd5d8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Derive_Euler.m
afcbc151134d1c30a155fdc17bbbd1fab05d2f814be13b17ca8275efd62b0335  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Differential_Equation.m
9169f50069e168231292203055dfb0e8ac0c17bcc76d49ed3861b36822978c0d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Discrete_Sys.m
288ef39b34844676e0e751218b5cdf2809bfde709f978612dfed0c06137fba84  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Equation.m
15287a51151db5dce3a56ab7996390236c45846927710b43c899f35e472dac48  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Forward_Euler.m
c5b878cc13e8b63afda278c021fb374b0c6763bdf0e05777fc98db246a4a0a7c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Multi_Solver.m
5a42bf73efcb15a486483d4283e99ecafcc82cbe8d03af8f069799394b3d6f88  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/Simulator.m
c20bc21d1a611c2726ade0245a79bfa119e97402d99d97d6f1a12ca55730a03e  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/StateSpaceReal.m
e1621c2015eaea4ccdae71d6e26ede0716e9f0d1a3f0d373656729714bac9432  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/StrictFeedbackSystem.m
d45ad8496728776d3c1a5996a06b645ad1eacfb78663198d1604a03bdcb6c31d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/TimeSliceSimulator.m
b039b1102b720d7bc11fd76ffc517f07a013a153b8cd8560e3a0f13fbfb54d1c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/itersolver.m
a02e419bae807a7ce981a8620d7b3cd4155d5ba27ee5911f435bba736a1eb575  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/ode4.m
7627e41d4118029dcf76d0a1eb2a6a00ef0a67664b881e66dfaa4f113876af03  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Solver/ode4step.m
384cb49d501d7406e4659ec97f359db21e80694febf599e8c20ae6593f63530e  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Aero2d.m
d6e0fb4f3a1d352f0e2cf0770b3f6b2505a73ff8b935593a74efc9e4ced07f2b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroGrossman.m
1b3de8478ed78ff98f57161f05950e56a8a8cc3ab55ca729d6a03f59ab08cadd  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroJacoCalc/AeroJacobianCalc.m
b67209f6161b5c79dff892205eddb7b79487e906a63752661b70dbc6bca48acd  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroPatil.m
201016ff644607b3727f4b488a42a38629a021e27a0990d22ba7c144bfab77bc  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroPatilFunc.m
f8ccf84daafe1e08d7aa113e6cbd07a446d14e7068d6c63b26bc29673ddcaa39  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroPatilNode.m
86a3dc1352d6adcef9c49f3132340c6e9933384d1c28cabf96105b1088332010  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroPatilNodeSeparate.m
4680752e123334f651fdf0c14d3979d4032999a9d0f00a229a7a1299f2e24d16  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AeroPatilNodeSeparate_before_stall.m
05253405d1f83ee58a7f36a9e651ca39bd6d0c38fff9b5b5e65664635434438b  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AttitudePosition.m
b63df00595a8aa28768a8472b69c7ec4337b41e1948a63b28ad93a6dce0a552c  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AttitudePositionBaumgarte.m
5b66ef584bbc20ade77ca69cfa52ddbaac4a5b3d770a73b2293412e7083643d0  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/AttitudePositionRef.m
0495777fd70d2908d2e37f90dfe1270487a3eaaa4c0fac67d2bdd9de958e2f04  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/BoundAttitudeTvr.m
e6d16490c4efed7bf42a2245d526ea9818680d12d9de4ee5689df1038b7a2980  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/BoundTvr.m
2b0831cf1d187ec494c89a672689c2cadc3725f6fa2fd0b5e80919ded3f311f4  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/BoundVO.m
bf43b036f20a86d04d9d7194f816dd514ccfc87b7e559c84018a39b6e99f69a8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/DistributedPropeller.m
2cf7b27a273656e2b73a0f3fae0488ed49c8b0428f3b6e54de829a92bebcef0d  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Engine.m
b630e5d3d4672b18e39e8ef5daae84dafda008baec63f0d56791fb29e0516c47  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/EnginePower.m
d9c5396a3f592e6d99691258c3caa3beffbbe004318694b8df828782a4aad1a3  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/EquationTerms.m
65d760a17ca933dec5fe62d53b4c8677623e56701f0d1a59974724fb68520e42  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/FollowerForce.m
1ad40eab8a37bc97aa499259ccb5510bf743c765f8e8400e319cbabd405eca72  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/FullyIntrinsic.m
78a2e6df9066ad01cd095b9bf1325a78d09be6280f800d218ffac4785ce34792  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Intrinsic_Lnm.m
d7bc4d9bfde007bb698954f2b7ade5363b42cbc4a61d8720748ca4fb3751ab6f  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Intrinsic_Lnm_Prev.m
fa480c382b83d07c773c63b82b405ea9ce44b9ba1653f43e656fa37fb71cd971  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/StaticForce.m
e5ebace9cd97443154ffddc553139cdb2ebd16f379375f6c17f01f4c3a985f84  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/StrainTvr.m
b1f7146bdb3ab464315a24dc4843155083dfbc2d96e0f7cbc34ce0a831edecf2  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Template.m
c212f1e597544346371be3daaf9c1553dc5e6abae4e2751863d81c62f33e80f8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/TvrDStrainDFM.m
fed9837f4f2eb7b6bb175e2365cc90211badb4d2117dfd58cfac943ae893b2a8  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind.m
5ec6ff53d147f55cba337edc43e7db4d2fb97ad8c92dce18b7997552907ea5a3  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind/INFINITE_WIND.m
a2aac18a6f55ea7138095638846bdb5a310b9816f2732d86a254855c6287d044  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind/ONE_MINUS_COS.m
2346cb9b707dfc91065308d05a8832be52ca58e9ee7ccebebf7fba096725ea7a  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind/SteadyWind.m
c14a006faa2df5cdbf95a7f5c87b5938d2fd91ff951dc292bc97481efe1c7382  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind/WindFieldReconstruction.m
93693c4ca443c0e4a2ae558826b00af096201365c25c1e79817587e7543835d3  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/Wind/WindTime.m
fe1841f9df83b460ce637b409b104f9a1e53e24bc8cf6739faad0cc75a430e99  Misc/MatlabLibraries.zip!/IntrinsicTheory/src/Terms/WindInput.m
297a171f6f68ad353773341dd1b9a43ca774ffe87ba44783b9e8cf4d2125447c  Misc/MatlabLibraries.zip!/Solvers/Tony5LinearSolver.m
a1ad85f68434f2eb340cef215e6c868a21412923e5ef05630017722c7d4d15e5  Misc/MatlabLibraries.zip!/Solvers/TonyFastProjection.m
684780dbbaecc62eedc1debfda852594219f599894bf699101244940f0109ee9  Misc/MatlabLibraries.zip!/Solvers/TonyGeneralizedAlphaStateSpace.m
8ba0530b66cad1f94e758283d8cd299c3aaf6925f81a37e27265608551425507  Misc/MatlabLibraries.zip!/Solvers/TonyRealStep.m
0f00f1fdf73c6538f041531a5993d2a9edc3c36e5d0a1c029d32f843d3891a65  Misc/MatlabLibraries.zip!/Solvers/TonySparseTensor3.m
e29b780bf30d9647dd57804cc6c7d72bdce36a830a17aedc3d53e20e7feadef8  Misc/SimLib.slx
0ded9b1f3642e1d26ca8bcaaf3ff6d1dad797b79d76c40bcde6f9021f5c0b1de  Params/InitParams.m
35e7e16dca6d27f658ef8003943cd917af65b9a4ad2edc1f40523a8825440085  Params/params_enable_Vbx_smc.m
9d95d98b80a6a505a42956cf3d652e5fc4b0fc6ee8fc5c32b07bc6314d5a657c  TonyFlight.slx
691327ba6850f90696362d9ef47ff870a8e1a3b6fe2a9076f36086820149e39d  cases/TonyAircraft.m
f3caa06c6197b4b48b6af2cdf0fe3f75cd5010469de79ec87734bf9c6ae4ea22  cases/TonyAircraft3.m
a9ad7570657f38e3e21cb0468ddf8660a628079c71b20edb10e51500ff5345a5  cases/TonyAircraft5.m
44fa9be44a0d9965fc210dbeadaf3cae4f4d6b9d3db4cf246be483068e89d413  cases/TonyAircraft7.m
5132b1a2872837ddd984ed3d0c469cffacee627386a2f2a81ff2ccf868a41ea4  cases/TonyAircraftPreprocess.m
554ac3d4be81e38d159d36819810c62ca87edf0823fdef7e9787631bab951eca  cases/主翼片条气动系数.csv
6b81621edeb732e92676e393d64726154c37710703b97501c63a028d67292554  cases/动态工况统计.csv
d4c704e2b351de46e25e156637081dbb704e942f7db1900653b50e707cb5e015  cases/正文尾翼系数.csv
9aa89243010b045bdd39beac30e55a4c01a5c61f8d21acd34c7a3a54bfe50b61  run_TonyAircraft.m
```

</details>

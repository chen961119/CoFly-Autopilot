# 三机控制与混控

[四页矢量 PDF](three-aircraft-control.pdf) · [可编辑 draw.io 源文件](three-aircraft-control.drawio) · [控制架构与任务时序](../control-architecture.md)

图中使用当前柔性三机 SIL 的 [A](../../tools/teensy_hitl/plants/flexible/params/A/params.cfg)、[B](../../tools/teensy_hitl/plants/flexible/params/B/params.cfg)、[C](../../tools/teensy_hitl/plants/flexible/params/C/params.cfg) 参数。控制路径根据当前工作区源码绘制。图示值代表这组三机参数，固件初始化值和其他飞机的 SD 参数可能不同。

[本机单舵效与控制参数开放前后的三机 SIL 完整曲线](ibs-local-eff-sil.pdf)包含 0°、+3° 两个构型偏置。三机 flexible，500 Hz，俯仰 PID 3°，空速目标约 13 m/s，滚转 0°、+5°、−5°、0° 各 4 秒。姿态取 50 Hz 日志，PWM 取完整 500 Hz 输出。对比旧版三个位置各有舵效与新版只读本机舵效，两段滚转角在日志采样点的最大差约 0.094°，副翼 PWM 最大差 2 μs。单独对比开放 11 个参数前后，保留默认值时两组共 16000 拍的 15 路 PWM 逐点相同。

## 1　总图

![三机控制、混控与测量反馈](signal-flow.png)

A 的 `flight_mode=1`、`pitch_controller=0`、`roll_controller=1` 选中增稳、俯仰 PID 和分段滚转 PID。[模式管理器](../../src/flight_mode_manager/control_modes.cpp)生成指令。[指令下发](../../src/mixer/command_generation.cpp)把飞行模式、俯仰控制器和俯仰角目标随混控分量发给 B、C。B、C 收到有效的上级选择后跟随 A，在收到前沿用自己的俯仰选择。地面站同步勾选控制参数写入，飞行时的控制指令另走实时链路。

每机用自己的 IMU 和俯仰参数计算升降舵。三机的俯仰角速度前馈 `Kff_pitch_rate` 分别为 0.5729578、0.5729578、0.5。A 机收到左右两侧的有效状态后承担滚转控制。构型闭环只属于等效滚转 PID。偏航控制也在 A 运行。[姿态调度](../../src/control/control_pipeline.cpp)在同一拍执行外环和内环。SIL 控制步长 2 ms，实机正常约 500 Hz。实机 [FlexPWM](../../src/mixer/actuators/actuator_flexpwm.cpp) 的刷新频率为 200 Hz。

## 2　各支路向混控器交付什么

![选择条件、运行位置、环间变量与混控接口](control-map.png)

| 控制支路 | 外环与内环之间 | 交给混控的字段 |
|---|---|---|
| [俯仰 PID](../../src/control/pitch_pid/pitch_pid_controller.cpp) | 角度 PI 经姿态运动学换算和目标滤波生成机体 q 目标，`rateTarget` 以 rad/s 记录 | `pitchPidControlOutput.pidOutput`，每机一个抬头正的控制量 |
| [俯仰 INDI](../../src/control/pitch_indi/pitch_indi_controller.cpp) | `q_ref` 是 q 目标，`q_dot_ref` 是角加速度目标。两者的差别在于量纲和所在控制环 | `pitchIndiControlOutput.indiOutput`，从受限升降舵指令换算得到，混控取负 |
| [等效 PID](../../src/control/equivalent_roll/equivalent_roll_controller.cpp) | 整机角度圆均值与指令作差，外环给出一个滚转角速度目标 | `equivalentRollControlOutput.pidOutput`，一个整机量 |
| [分段 PID](../../src/control/segmented_roll/segmented_roll_controller.cpp) | BA、AC 各自计算两端角度的短弧中点和平均 p，各自持有独立的串级 PID 状态 | `segmentedRollControlOutput.pidOutputs[0..1]`，按 BA、AC 排列 |
| [滚转 IBS](../../src/control/roll_ibs/roll_ibs_controller.cpp) | `angleRef → rateRef → accelerationRef → increment`。两段残差经[分配器](../../src/mixer/ibs_master_mixer.cpp)反演出三机角度 | `rollIbsControlOutput.deflectionRad[0..2]`，按 A、B、C 排列，单位 rad |
| 等效滚转 PID 的构型环 | `rateTargets` 为相邻两机的相对角速度目标，反馈为子机 p 减去父机 p | `configurationControlOutput.pidOutputs[0..1]`，按 AB、AC 排列 |
| [偏航](../../src/control/yaw_rate_pid/yaw_rate_pid_controller.cpp)与[空速](../../src/airspeed/throttle_controller.cpp) | 偏航只有角速度环。空速通过独立的 PI 调基础油门 | `yawRateControlOutput.pidOutput` 和 `throttleControlOutput.throttleCommand` |

[输出结构定义](../../src/control/control_types.h)与[混控快照](../../src/control/control_snapshots.cpp)给出了各字段的单位、维度和更新位置。控制器内部的角速度参考和角加速度参考只供环间计算与记录。混控器读取输出列中的字段。

## 3　两种增量控制实际共用了什么

![各控制环的信号、增益与限幅](loop-signals.png)

地面站“PID控制”中的 `roll_pid_rate_limit_dps`、`pitch_pid_rate_limit_dps` 分别限制滚转和俯仰 PID 的目标角速度。两者默认均为 240°/s，按正数输入。滚转限幅由等效、分段两种 PID 共用，构型环的相对角速度限制独立。

“增量式控制”中可修改 [INDI 俯仰外环](../indi-variable-naming.md)和 [IBS 的两个反馈增益及两级指令模型](../roll-ibs.md#控制与指令模型)。指令模型按实测控制周期积分。

| 项目 | 俯仰 INDI | 滚转 IBS | 判断 |
|---|---|---|---|
| 空速区间 | 各机使用自己的 `airspeed_min/max` | 使用 A 机的 `airspeed_min/max` | 复用[空速限幅函数](../../src/parameters/control_parameters.h)和平方调度，当前都是 10～20 m/s。各机参数独立，改动区间也会改变空速 PI 的目标范围 |
| 参考空速 | `indi_pitch_eff_ref_mps` = 15 | `ibs_roll_eff_ref_mps` = 15 | 当前值相同，标定基准独立。若两种标定总在同一速度下定义，可考虑合并，届时需同时折算两套舵效 |
| 舵效 | `indi_pitch_effectiveness` = −275，单位 (rad/s²)/rad | `ibs_roll_eff` 本机值，固件默认 −233.68124，单位 (m/s²)/rad | 对应角加速度和法向加速度两种不同响应，不能共用数值。可统一名称中的 effectiveness 和 eff，并在说明中写明响应量 |
| 增量与行程 | 0.7，上 15°、下 20° | 0.2，上 12°、下 24° | 分开标定。IBS 中额外的 1.5 是两段角加速度差转换用的几何系数 |
| 舵机估计 | 在 PWM 历史上延迟，再转换回角度，一阶系数 dt/(τ+dt) | [直接在角度上延迟](../../src/mixer/aileron_actuator_model.cpp)，一阶系数 1−exp(−dt/τ) | 默认均延迟 10 ms、惯性 15 ms、限速 800°/s。2 ms 步长时系数约 0.11765 和 0.12483。可统一离散算法，仍保留各自的舵机参数 |
| 空速反馈 | [本机新鲜测量](../../src/sensors/sensor_processing.cpp)，0 m/s 进入下限、负值回退 | [A 机滤波空速](../../src/control/control_snapshots.cpp)，0 或过期回退参考舵效 | 有效的零空速在两路含义不同。建议用独立有效标志区分低速和缺样。修改 `airspeed_lpf_hz` 会影响 IBS 和空速 PI，俯仰 INDI 不经过该低通 |
| 角度外环与目标滤波 | INDI 的 P = 5 为源码常量，`pitch_des_local_rate_lpf_fc` 只滤目标斜率前馈 | IBS 的 k₁ = 0.5、k₂ = 24 和[指令模型](../../src/control/command_model/roll_command_model.cpp)整形数值均为源码常量 | 改 PID 的角度 P 对这两条支路无效。建议给俯仰目标滤波加 `indi_pitch_` 前缀，并在后续版本将两路常量独立参数化 |

本次保持现有控制律、标定值和 SD 键名。表内建议尚未实施。另一个容易混淆的地方是 `indi_pitch_rate_limit_rad_s` 与 `ibs_roll_rate_limit_rad_s` 限制的是舵面命令速度，机体 q、p 的目标限幅位于外环。

## 4　三机分配与最终 PWM

![六片副翼分配系数、构型修正、本机叠加与输出映射](mixer.png)

图中的 1.5 是 BA、AC 共用的相邻机身中心距 `ibs_roll_segment_length_m`（m），0.2 是无量纲增量增益 `ibs_roll_increment_gain`。

当前 [ControlIntent](../../src/control/control_sample.h) 将混控策略初始化为 1。[主机混控](../../src/mixer/common_master_mixer.cpp)在三种滚转分配中选一路。等效滚转 PID 在分配内部加入构型修正。公共混控再叠加刹车和本机贡献。[从机混控](../../src/mixer/slave_mixer.cpp)计算本机的升降舵、交联和差动阻尼，再[加上 A 下发的分量](../../src/mixer/command_fusion.cpp)。三机均在本机进行 [PWM 映射和限幅](../../src/mixer/actuators/actuator_output.cpp)。

- [分段分配](../../src/mixer/segmented_master_mixer.cpp)中若 BA 和 AC 输出相同，六片副翼的基础贡献恰好退化为[等效分配](../../src/mixer/equivalent_master_mixer.cpp)的策略 1 系数。原始滚转 PID 输出参与这条路径。两项滚转输出低通仍计算，其结果供其他策略和日志使用。
- 只有[等效滚转 PID](../../src/mixer/equivalent_master_mixer.cpp)使用 `configurationControlScale` 和相邻机身角差闭环。分段 PID 和 IBS 使用 `configurationAngle` 生成两段目标，BA 为整机目标加偏置，AC 为整机目标减偏置。两种模式都保留相邻机身角差与角速度差测量供记录。
- IBS 先求两段增量，按 `B = ΔL、A = ΔR − ΔL、C = −ΔR` 分配，再分别叠加三机舵角估计。三机增量自然相消，浮点计算会留下微小余差。各机同向副翼贡献按正、负两个行程分别归一化，再叠加其他量。一般不能从最终六路 PWM 直接检验三机零和。应核对 `deflectionRad[0] + deflectionRad[1] + deflectionRad[2]`。

## 5　三机闭环验证

[查看三组完整曲线](roll-mixer-sil.pdf)。每页按 B、A、C 排列，依次显示滚转角、混控后的副翼逻辑量、副翼 PWM、实际副翼偏角和实际升降舵偏角。

使用三机柔性 SIL、俯仰 PID、混控策略 1。测试参数副本中设 `configurationAngle=3°`。等效滚转 PID 开启构型闭环（倍率 1），分段 PID 与 IBS 关闭构型闭环（倍率 0）。每组运行 8 s，步长 2 ms。脚本滚转指令从 0° 开始，在 1、4、7 s 依次切到 +5°、−5°、0°，俯仰指令 3°，油门 0.30，偏航指令为零。图中灰线采用飞控收到的整机目标，受遥控通道量化与标定影响。

三组各 4,000 拍。逐拍核对改动前后的滚转控制输出、A 下发的两组作动器分量和俯仰目标、三机本地混控结果及 15 路 PWM，全部一致。实际舵面、机翼变形及梁载荷记录也一致。程序内控制输出和混控值由测试版每拍记录，图中机体滚转角取自 50 Hz 飞行日志。另用未加记录代码的改动前、后 SIL 库复核了同一输入下的 PWM 和模型响应。

[控制与混控回放](../../tools/testing/rtos_replay/replay.cpp)还覆盖了两种俯仰算法、三种滚转算法、构型倍率 0 和 1，以及切换时的积分重置。对分段 PID 和 IBS 人为注入残留的等效滚转和构型输出，三种混控策略的本机舵令与从机目标均不受影响。以上结果限于软件测试。


## 6　IBS 两段增量分配验证

[查看原版与两段反演的三组完整曲线](ibs-two-segment-sil.pdf)。保留原三路舵机模型、混控、参数和日志接口，只替换增量求解并取消 A 机强制回算。工况 1、2 均采用俯仰 PID，滚转 ±5°，段目标偏置分别为 0° 和 3°。工况 3 使用俯仰 INDI，偏置 3°，滚转 ±8°，俯仰 3° 至 5°，油门杆在 0.30 至 0.50 间变化。三组从 10 m/s 配平开始，保留空速闭环、10 ms 延迟和 15 ms 舵机惯性。每版运行 15,000 拍。

50 Hz 日志中，三机滚转角最大绝对差 0.0131° 以内，俯仰角最大绝对差 0.0154° 以内。15 路 PWM 全拍对比的最大差为 1 μs，两版的副翼和升降舵均未触及 PWM 端点。以上只反映所列工况。

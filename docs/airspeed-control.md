# 简单空速控制

本项目提供可选的空速 PI：根据目标空速与测量空速的误差调整基础油门。源码默认关闭，手动模式始终为油门直通；俯仰仍由遥控和原有姿态控制器负责，没有高度环或 TECS。空速控制与油门到 PWM 的行程映射是两个独立环节。

## 使用方式

`airspeed_control_enabled=0`（源码默认值）时，手动和增稳均使用遥控基础油门。设为 1 后，A 主机在增稳模式、反馈和参数有效、杆量超过 2% 时运行空速闭环；手动模式仍为直通。B～G 不运行独立空速环，接收主机混控后的油门。SD 已保存的开关值会覆盖源码默认值。

`FlightTasks::airspeed()` 使用目标快照中的 `automaticThrottle`，由增稳模式和空速开关共同决定。飞行锁定独立于该开关。因此锁定时仍可能运行 PI、更新滤波和积累积分；输出层将本机实际 PWM 强制设为 `pwm_channel4_trim`。不能将“锁定输出安全位置”理解为“空速环已停止或积分已清零”。身份无效或有待重启参数时，主循环会提前返回，不执行该次控制更新。

遥控归一化输入 -1～1 在准备目标时转换为 `manual_input[2]=(radio_channel3_normalized+1)/2`，并赋给 `targets.throttle`。手动混控直接读取 `manual_input[2]`，增稳油门控制器读取 `targets.throttle`。油门目标、手动基础油门和 PI 基础油门使用 0～1；混控差动叠加后可超出该范围，机间协议传输这个混控结果，最终由各机 PWM 输出层限幅。令 `u=targets.throttle`，闭环激活时的目标和基础输出为：

```text
V_target = airspeed_min + u * (airspeed_max - airspeed_min)
error = V_target - V_filtered
throttle = constrain(throttle_cruise + Kp_airspeed * error + integral, 0, 1)
```

仅在增稳且 `airspeed_control_enabled=1` 时，杆量不超过 2% 会把基础油门置为 0 并清除积分，即使此时反馈无效也如此。手动或开关为 0 时，近零杆仍按实际杆量直通，例如 0.01 输出基础油门 0.01。基础油门为 0 不保证编队各机最终输出最低 PWM：mixer 仍可能叠加偏航/滚转差动。

五路均直接调用 `actuatorCommandToPwm`，输入范围由 `pwm_channelX_mode` 决定：mode=0 接收 -1～1，按 min/trim/max 三点插值；mode=1 接收 0～1，按 min/max 两点插值，trim 仅决定上电、锁定及异常回退位置。没有单独的油门转换函数，也不自动调整调用方的指令范围。当前油门输出为 0～1，因此通道4应设置 mode=1；普通 1000～2000 μs 电调再配置 trim=1000、min=1000、max=2000、rev=1，最终命令 0/0.5/1 对应 1000/1500/2000 μs。mode 编译默认仍为 0，须设置并保存 `pwm_channel4_mode=1`；旧 SD 保存的模式也须核对。速度控制器不会修改安装参数，见 [执行器配置](firmware-guide.md#执行器锁定与限幅)。

## 空速与滤波

日志和遥测中的 `airspeed` 保留最近有效样本的单次换算结果，单位 m/s。`throttleControlOutput.filteredAirspeed` 是控制器使用的空速。两者均采用固定空气密度 1.225 kg/m³。USB 诊断的 `dp` 是扣除零点后的带符号差压，单位 Pa。静置时要同时检查 `dp` 和校零状态，负偏差也会使显示空速为零。

上电探测不到 MS4525 时，飞控跳过校零和采集任务，控速任务等待通知，基础油门继续跟随杆量。接好后需重启飞控。检测到 MS4525 时，主机按以下顺序更新基础油门。

1. `AirspeedSensor` 独占 Wire2，每 5 ms（200 Hz）采集一组压力，并对带符号差压做一阶低通。首次立即发布，之后每 20 ms（50 Hz）对本窗口的低通差压取均值，再按 `sqrt(max(平均差压, 0) / 0.6125)` 换算空速。这样零点附近的正负噪声可以相互抵消。每窗通常有 4 个样本，按实际数量求均值，错过调度时不补读或补发。运行中校零仍每 20 ms 读取一次标定压力，暂停普通采集并按 50 Hz 发布无效标志。
2. `AirspeedSensor` 写入空速快照后发送任务通知。`AirspeedBasedControl` 等待通知，取走最新快照，再读取目标和模式，计算完整的 PI 输出。若取数前连续发布多次，只处理最新的一份，每份最多消费一次。无效样本也会触发该任务，清除积分并改用遥控油门。有效零空速仍可用于控制。
3. `Mixer` 由 `ImuBasedControl` 的增稳或手动分支触发，直接使用已发布的基础油门进行分配。空速发布不触发混控。重复混控不会改变比例项、滤波和积分。

正常控速时，两次空速更新之间改变杆量，油门保持上次结果，等下一次空速更新再重算。切换模式、控速开关或跨过近零杆阈值时，Flight Mode Manager 立即作废旧闭环输出。直通期间跟随遥控输入，增稳且控速开启时近零杆输出 0；重新进入控速时，在收到下一次有效空速前沿用直通逻辑。

本次开机已完成校零、压力通过[驱动检查](../lib/MS4525/MS4525.cpp)、差压有限且绝对值不超过 6125 Pa（对应 100 m/s）时，采集结果才有效。处理规则如下。

| 采集情况 | 50 Hz 发布与控速行为 |
| --- | --- |
| 窗口内部分读数被驱动拒收 | 跳过这些读数。只对其余样本滤波和求均值，保留积分。 |
| 整个窗口无新测量，距最后有效读数不超过 1 秒 | 标记 `held=1`，保留上次反馈和实际采样时刻。已在控速时保留积分、按当前目标计算比例项。切换模式、控速开关或回低后，旧反馈不能重新启动控速。 |
| 正常轮询，连续超过 1 秒无新测量 | 清空低通和积分，发布无效反馈，基础油门直通。恢复后的第一个有效窗口即可控速。 |
| 未校零、正在校零、非有限值、差压越界、显式无效的仿真输入、重复或过旧的时间戳 | 直接重置滤波状态，不等待 1 秒。发布时仍无效则直通。 |

缺样处理参考 PX4 的[差压累积](https://github.com/PX4/PX4-Autopilot/blob/a3a84e606d9c86bb994675850eb6b46fceccbd38/src/modules/sensors/vehicle_airspeed/VehicleAirspeed.cpp#L117-L145)与[空速源超时](https://github.com/PX4/PX4-Autopilot/blob/a3a84e606d9c86bb994675850eb6b46fceccbd38/src/modules/airspeed_selector/airspeed_selector_main.cpp#L440-L489)。这里由本机油门 PI 暂停积分，保留 50 Hz 唤醒和首个有效窗口恢复的约定。

低通采用 `tau=1/(2*pi*airspeed_lpf_hz)` 和 `alpha=dt/(tau+dt)`。截止频率为 0 时同时旁路低通和窗口平均，只换算最新有效差压。首次、失效后或采集任务停顿超过 100 ms 后，用首个有效值初始化滤波，首拍积分为零。超过 100 ms 的旧输入直接拒收。模式变化不会重置仍有效的测量低通。低通的 `dt` 取相邻采集尝试间隔（通常 5 ms），PI 的 `dt` 取本发布周期时长（通常 20 ms），均不补算跳过的周期。HIL 和 SIL 将模型空速换算为差压后走相同流程，2 ms 步长下采样间隔交替为 6 ms 和 4 ms，发布间隔保持 20 ms。

如果 `AirspeedSensor` 整个任务停止调度，它无法发布无效标志。Mixer 不额外检查超时，闭环输出会保持到下一次空速处理或模式、开关、近零杆状态改变。

`flat2s=1` 表示持续收到测量，但发布空速超过 2 秒没有变化。PX4 的[卡值检查](https://github.com/PX4/PX4-Autopilot/blob/a3a84e606d9c86bb994675850eb6b46fceccbd38/src/modules/airspeed_selector/AirspeedValidator.cpp#L199-L215)要求确认处于固定翼飞行中。本机没有等价状态，仅作诊断，地面静置也可能触发。双读一致的错误、空速管堵塞和持续偏置可能通过检查。退回直通后，同一杆量重新表示油门，输出可能变化。

## 参数

均为本机 SD 参数，可在现有地面站修改并保存，下一周期生效；旧参数文件缺项时使用默认值。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `airspeed_control_enabled` | 0 | 0 直通；1 增稳时空速 PI |
| `airspeed_min` | 10 m/s | 目标空速和 IBS、INDI 舵效计算共用的下限，必须小于 `airspeed_max` |
| `airspeed_max` | 20 m/s | 目标空速和 IBS、INDI 舵效计算共用的上限，默认中杆目标为 15 m/s |
| `throttle_cruise` | 0.5 | PI 的基础油门 |
| `Kp_airspeed` | 0.04 | 比例增益，油门/(m/s) |
| `Ki_airspeed` | 0.01 | 积分增益，油门/((m/s)·s) |
| `airspeed_lpf_hz` | 2 Hz | 差压低通截止频率，0 关闭低通和窗口平均 |

`V_cruise` 仍单独用于偏航协调转弯，不决定速度环目标。速度积分项限制为 ±0.3；基础油门饱和时停止同方向积分，允许反向退出饱和。`Ki_airspeed=0` 时清除 I 项。手动、近零杆、速度环禁用和无效反馈都会清除积分，退出这些条件后从零积累；锁定本身不会清除积分。飞行模式、闭环开关或近零杆状态变化后，空速任务在首个新样本清零积分，下一次采样再累积，避免把跨越切换时刻的整段时间算入新状态。

这些默认值仅为初始值，尚未经过实机调参。先根据实际机型确定目标范围和配平油门，再从 `Ki_airspeed=0` 调整比例，最后增加积分消除稳态误差。当前没有油门变化率限制或无扰切换；抗饱和针对基础油门，不反馈 mixer 差动和各机最终 PWM 的饱和状态。

日志增加 `throttleControlOutput` 下的 `airspeedTarget`、`filteredAirspeed`、`airspeedError`、`integralTerm`、`speedControlActive`，配合原始 `airspeed` 和 `throttleCommand` 检查闭环行为。未启用闭环时，目标、误差和积分发布为 0；有效反馈下仍更新滤波值。

## 软件验证

在仓库根目录运行工程回放，需安装 Python 和 g++。可以用 `CXX` 指定编译器路径。

```powershell
python tools/testing/rtos_replay/run.py 1 3 5 7
```

[驱动测试](../tools/testing/rtos_replay/ms4525.cpp)覆盖温度最低位不一致、20 ms 边界和计时器回绕。[空速切换用例](../tools/testing/rtos_replay/replay.cpp)覆盖 200 Hz 采集、50 Hz 发布、四个采样位置缺帧、1 秒保持与超时、恢复、校准、切换模式和回低。测试在主机上运行，不驱动实际电调。

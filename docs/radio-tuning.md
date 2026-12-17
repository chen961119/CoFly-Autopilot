# CH5～8 可映射参数清单

按用途列出当前 `flexible` 分支中飞控和地面站共同允许映射的 57 项参数。默认值取自固件参数表，已保存的实机值以读取结果为准。上下限只用于输入校验，实际映射范围由用户设置。

- 51 个 `float` 参数支持连续调节或等间隔分档。端值也可以是小数。选择 3 档时依次取负端值、中点和正端值。
- 6 个 `int` 参数都是 0/1 开关。刹车阈值为 0.2，其余开关为 0，等于阈值时取负端值。多值整数的调节规则见[遥控输入说明](../tools/ground_station/README.md#通过遥控器修改参数)。
- CH5～8 默认均不绑定。主机由 `flight_mode` 决定飞行模式，默认手动。任一路绑定该参数且端值设为 1、0 可恢复旧开关方向。保存映射时立即应用当前有效通道值，映射只修改接收该通道的本机参数。参数的实际作用取决于主从机身份、控制模式和启用的算法。

## 控制器与开关（6 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `flight_mode` | int | 0 | 0 | 1 | 主机飞行模式，0 手动，1 增稳。从机跟随主机命令 |
| `roll_controller` | int | 0 | 0 | 1 | 主机滚转，0 等效 PID，1 分段 PID |
| `pitch_controller` | int | 0 | 0 | 1 | 本机增稳俯仰，0 PID，1 INDI |
| `brake_enabled` | int | 0 | 0 | 1 | 主机副翼刹车，0 关闭，1 开启 |
| `integralControlEnabled` | int | 1 | 0 | 1 | 滚转、俯仰、构型、空速积分，0 关闭，1 开启 |
| `airspeed_control_enabled` | int | 0 | 0 | 1 | 增稳油门，0 直通，1 空速 PI |

## 滚转（13 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `Kp_roll_angle` | float | 7.5 | 0 | 10 | 滚转角比例 |
| `Ki_roll_angle` | float | 0 | 0 | 10 | 滚转角积分 |
| `B_loop_roll` | float | 1 | 0 | 1 | 滚转角环滤波系数 |
| `Kp_roll_rate` | float | 0.17188734 | 0 | 11.459156 | 滚转角速度比例 |
| `Ki_roll_rate` | float | 0.11459156 | 0 | 11.459156 | 滚转角速度积分 |
| `Kd_roll_rate` | float | 0.0002 | 0 | 1.1459156 | 滚转角速度微分 |
| `Kff_roll_rate` | float | 0.13750987 | 0 | 11.459156 | 滚转角速度前馈 |
| `i_limit_roll_angle` | float | 0.8 | 0 | 10 | 滚转角积分限值（rad·s） |
| `i_limit_roll_rate` | float | 0.8 | 0 | 10 | 滚转角速度积分限值（rad） |
| `k_Clp` | float | 0.018 | 0 | 3.5809863 | 滚转阻尼系数 |
| `maxRoll` | float | 80 | 0 | 180 | 最大滚转指令（°） |
| `roll_pid_lpf_fc` | float | 7 | 0.1 | 200 | 滚转指令滤波截止频率（Hz） |
| `roll_pid_dot_lpf_fc` | float | 10 | 0.1 | 200 | 滚转指令导数滤波截止频率（Hz） |

## 俯仰 PID 与指令（12 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `Kp_pitch_angle` | float | 3.6 | 0 | 10 | 俯仰角比例 |
| `Ki_pitch_angle` | float | 0 | 0 | 10 | 俯仰角积分 |
| `B_loop_pitch` | float | 1 | 0 | 1 | 俯仰角环滤波系数 |
| `Kp_pitch_rate` | float | 0.31512678 | 0 | 28.64789 | 俯仰角速度比例 |
| `Ki_pitch_rate` | float | 0.2864789 | 0 | 28.64789 | 俯仰角速度积分 |
| `Kd_pitch_rate` | float | 0 | 0 | 2.864789 | 俯仰角速度微分 |
| `Kff_pitch_rate` | float | 0.5729578 | 0 | 28.64789 | 俯仰角速度前馈 |
| `i_limit_pitch_angle` | float | 0.8 | 0 | 10 | 俯仰角积分限值（rad·s） |
| `i_limit_pitch_rate` | float | 0.8 | 0 | 10 | 俯仰角速度积分限值（rad） |
| `Trim_pitch_angle` | float | 3 | -30 | 30 | 俯仰指令配平（°） |
| `maxPitch` | float | 60 | 0 | 180 | 最大俯仰指令（°） |
| `pitch_des_local_rate_lpf_fc` | float | 5 | 0.1 | 200 | 本机俯仰指令角速度滤波截止频率（Hz） |

## 偏航（7 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `Kp_yaw` | float | 0.1 | 0 | 10 | 偏航角速度比例 |
| `Ki_yaw` | float | 0.03 | 0 | 10 | 偏航角速度积分 |
| `Kd_yaw` | float | 0 | 0 | 1 | 偏航角速度微分 |
| `Kff_yaw_rate` | float | 0.03 | 0 | 10 | 偏航角速度前馈 |
| `i_limit_yaw_rate` | float | 0.1 | 0 | 10 | 偏航角速度积分输出限值 |
| `maxYawRate` | float | 40 | 0 | 720 | 最大偏航角速度（°/s） |
| `V_cruise` | float | 13 | 0.1 | 100 | 协调转弯参考巡航空速（m/s） |

## 构型与分段目标（7 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `configurationAngle` | float | 0 | -30 | 30 | 对称分段角偏置（°），正值为上反 |
| `configurationControlScale` | float | 0 | 0 | 2 | 构型输出系数，0 关闭，1 原始尺度 |
| `Kp_Flap` | float | 6 | 0 | 300 | 相对滚转角比例 |
| `Kp_FLAP_RATE` | float | 0.22918312 | 0 | 11.459156 | 相对滚转角速度比例 |
| `Ki_FLAP_RATE` | float | 0.22918312 | 0 | 11.459156 | 相对滚转角速度积分 |
| `Kff_FLAP_RATE` | float | 0.11459156 | 0 | 11.459156 | 相对滚转角速度前馈 |
| `i_limit_FLAP_RATE` | float | 0.8 | 0 | 10 | 相对滚转角速度积分限值（rad） |

## 俯仰 INDI（6 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `indi_pitch_q_gain` | float | 25 | 0.01 | 1000 | 俯仰角速度误差增益（1/s） |
| `indi_pitch_effectiveness` | float | -113.65 | -10000 | -0.001 | 升降舵控制效能（rad/s² 每 rad） |
| `indi_pitch_servo_delay_s` | float | 0.03 | 0 | 0.2 | 舵机纯延迟（s），延迟线最多 63 个采样周期 |
| `indi_pitch_servo_tau_s` | float | 0.015 | 0 | 1 | 舵机时间常数（s） |
| `indi_pitch_rate_limit_rad_s` | float | 13.962634 | 0.017453292 | 87.266464 | 升降舵速率限值（rad/s） |
| `indi_pitch_cmd_lpf_fc_hz` | float | 6 | 0 | 200 | 升降舵指令低通截止频率（Hz），0 关闭 |

## 副翼混控（2 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `brake_aileron_offset` | float | 0.2 | 0 | 1 | 刹车副翼归一化偏置，正值下偏 |
| `elevator_aileron_gain` | float | -0.05 | -1 | 1 | 本机升降舵到副翼的交联增益 |

## 空速与油门（4 项）

| 参数 | 类型 | 默认值 | 最小值 | 最大值 | 用途 |
| --- | --- | ---: | ---: | ---: | --- |
| `throttle_cruise` | float | 0.5 | 0 | 1 | 巡航油门基准 |
| `Kp_airspeed` | float | 0.04 | 0 | 1 | 空速比例 |
| `Ki_airspeed` | float | 0.01 | 0 | 1 | 空速积分 |
| `airspeed_lpf_hz` | float | 2 | 0 | 20 | 空速反馈低通截止频率（Hz），0 旁路 |

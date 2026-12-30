# 三机柔性 SIL 整定结果

本目录只保留两组已在当前 10 ms 延迟对象上完成跟踪和升速对照的参数。三份文件对应三块虚拟板，按板号与 CRC32 区分，保留 12 月 23 日各机特有的 PWM 端点。配置中 flight_mode=1 供仿真启动使用，原始试飞文件和硬件均未改动。这里没有实机验证。

| 目录 | 滚转与俯仰 | 选择依据 |
|---|---|---|
| pid9 | 分段 PID + 俯仰 PID | 兼顾常规跟踪和高速舵量，另测了 30 ms 固定延迟以及 20 ms 加 50 Hz 保持 |
| mix_g20 | IBS + INDI | 同相 0.20，反相 0.10，关三机本地差动阻尼，保留法向加速度零和约束 |

INDI 采用固定舵效 −275.768 s⁻²，来自校正模型在 17 m/s 的升降舵雅可比，Kq 为 35 s⁻¹，命令低通 2.5 Hz。舵位估计使用 10 ms 延迟、15 ms 惯性和上下各 20° 行程。未将该值写成全部机型的默认值。IBS 使用 A/B/C 三机 10 m/s 同向副翼常数 −103.85833/−100.39639/−100.39639，随后乘 (V/10)²，计算空速限制 8～20 m/s。ibs.txt 为 SIL 试验入口，第三个值 0 表示关闭本地阻尼，上表描述历史试验条件。当前板载控制使用 `ibs_roll_increment_gain` 统一缩放两段增量，约束三机舵角增量之和为零。俯仰舵效按 15 m/s 基准随空速平方调度。为匹配当前虚拟文件格式，参数样例补入滚转和俯仰增量系数 0.2、0.7。仅加载参数文件无法重现历史试验算法。

从 tools/teensy_hitl 在 PowerShell 执行以下命令，可把所选参数复制到 SIL 脚本所需的工作目录。若运行过 calibration/tuning.py 已有相同内容，直接使用 MATLAB 即可。

```powershell
New-Item -Path runs/tuning_1223/profiles -ItemType Directory -Force
Copy-Item -Path calibration/selected/pid9,calibration/selected/mix_g20 -Destination runs/tuning_1223/profiles -Recurse -Force
```

同一目录下运行 MATLAB，使用已构建的三机节点、MEX 和模型。

```matlab
for task = {'train','extended','challenge','speed'}
    runFlightTuningSil(["pid9" "mix_g20"], task{1});
end
```

通过 calibration/audit_tuning.py 和 calibration/audit_speed.py 复核时序。包含实测输入、校正模型、各组响应、完整报告和复算脚本的归档在工作区 `tools/teensy_hitl/runs/Bailuyuan_202611_calibration_SIL.zip`。

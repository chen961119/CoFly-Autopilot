# 三机柔性 SIL 的 INDI 俯仰舵效对比

解压后打开 Report.html。Viewer.html 自带时序，可单独打开，支持选择飞机、切换曲线和放大。original 下为 12 组 MATLAB FIG 和全尺寸 PNG，每张 30 条原始曲线。overview 下为全程叠图、局部图、频谱与实际舵效。flight 只包含 2026-11-20 柔性 1 日志的选定列、来源哈希、逐秒筛选及统计。SHA256SUMS.txt 对应初始归档，复算前可校验。完整仿真工作目录和 MAT 留在工程的 runs/pitch_indi_10_20_work。

固定组与动态组均使用 profiles 内同一批三机虚拟参数。只切换 INDI 增量计算中 G 的取法，代码见 reference/fixed/law.cpp 和 reference/dynamic/law.cpp。基准 −275.768 s⁻²，动态组为 G × (clamp(V,10,20) / 15)²。边界外函数测试和闭环试验分别进行。SIL 使用三机本地空速，未测试传感器偏差、失效切换或旧 50 Hz PWM。虚拟参数和诊断程序用于本次软件仿真，没有刷写硬件。

## 时序与统计

- records 按工况和组别保存。tracking、segments、indi 为 50 Hz。response、elevator、aileron、schedule 为 500 Hz。时间单位秒，角度单位度，角速度单位度每秒，角加速度单位度每平方秒，舵机 PWM 单位微秒，空速单位 m/s。升降舵曲线为相对起始配平的舵偏。
- schedule.csv 的 V 为实际参与计算的本机空速，G 为带符号舵效，qdref 和 qdmeas 为指令和反馈俯仰角加速度，inc 为限制前的修正增量，hatBefore 为当前舵偏估计，rateHit / travelHit 对应限速和限幅，command 为最终命令。后缀 A、B、C 标识飞机。air_1.bin 至 air_3.bin 为对应的原始控制器跟踪记录，每行 10 个小端 float32，时间为微秒，角度使用弧度。跟踪只在桌面试验节点启用。
- sil.json 的 aborted 是仿真停止时结束协议的应答。检查每机提交数和周期数等于仿真时长乘 500、参数应答非零、错误列表为空、三机结束掩码为 7。tables/conditions.csv 给出时长、脚本和会话号。steps.csv 的响应时间单位毫秒，空格分隔的 crossing90_ms 列为 90% 穿越时刻。dwell.csv 为驻留统计。schedule_checks.csv 为逐周期核对结果。
- reference 保存舵效静态导数、三机模型数据和本次相关源码快照。manifest.json 记录两组诊断节点及无诊断节点的哈希。此包可独立复算数据和生成图表，完整 SIL 重跑需要原 CoFly-Autopilot 工程及其 Simulink 模型和构建环境。

## 从归档复算

本次环境为 Windows、Python 3.13.5、NumPy 2.4.6、Pillow 12.2.0、Node.js 24.16.0、MATLAB / Simulink R2025b Update 5 和微软雅黑字体。Node.js 仅用于检查交互页，MATLAB 仅用于 FIG 导出、逐点校验和完整 SIL。建议先复制归档，再在副本目录运行以下命令。

```powershell
python -B code/analyse.py .
python -B code/diagnostic.py .
python -B code/plot.py records overview
python -B code/detail.py .
python -B code/focus.py .
python -B code/schedule_plot.py .
python -B code/flight.py .
python -B code/viewer.py .
node code/check_viewer.cjs .
python -B code/report.py .
```

```matlab
addpath('code')
verifyPitchSpeed(pwd)
% 需要重新导出时运行
exportPitchSpeed(pwd,fullfile(pwd,'original'),1:12)
verifyPitchSpeed(pwd)
```

report.py 中的文字结论和汇总数字对应本次 12 次试验。修改参数或工况后需重新审阅文字。原始数据与图表复算无需外部飞行记录。如需从原始日志重新抽取选定列，给 flight.py 追加“飞行试验”根目录参数，程序会核对 sources.json 中的 SHA-256。

## 从完整工程重跑

以下命令均在原工程 tools/teensy_hitl 下运行。需要原有的三机 flexible 模型、SIL 构建环境、当前飞控代码和与新构建匹配的 build/sil/n3/parameters.tsv。将 code 中的脚本放在 calibration/pitch_indi_speed 下，归档放在 runs/pitch_indi_10_20。使用新的空工作目录，避免重复记录。MATLAB 运行期间脚本会切换三机桌面节点，结束后装回本次构建的无诊断动态节点。

```powershell
$scriptDir = 'calibration/pitch_indi_speed'
$workDir = 'runs/pitch_indi_replay_work'
$compiler = 'C:/ProgramData/MATLAB/SupportPackages/R2025b/3P.instrset/mingw_w64.instrset/bin/g++.exe'
python -B "$scriptDir/profiles.py" runs/pitch_indi_10_20/profiles/fixed $workDir
python -B "$scriptDir/test_bounds.py" $compiler
python -B "$scriptDir/build_speed.py" $compiler $workDir
```

```matlab
addpath('calibration/pitch_indi_speed')
runSpeedSil(fullfile(pwd,'runs','pitch_indi_replay_work'))
```

```powershell
python -B calibration/pitch_indi_speed/analyse.py runs/pitch_indi_replay runs/pitch_indi_replay_work
```

新生成的结果包含 records、profiles 和 tables。将归档中的 code、reference、flight 和 README.md 复制到该目录，按前面的步骤绘图并重新导出 FIG。新一轮构建哈希以新工作目录 build/manifest.json 为准。

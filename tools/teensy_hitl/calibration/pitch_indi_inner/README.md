# 三机柔性 SIL 的俯仰内环整定

解压后打开 Report.html。Viewer.html 可离线单独打开，有 7 个工况、A/B/C 切换、图例开关、光标读数和选区放大。三组叠图在 overview/compare_A.png、compare_B.png、compare_C.png。original 下是 35 次原始三机 SIL 的 PNG 和 MATLAB FIG，每张图 16 个坐标区、48 条原始曲线。

## 参数与重复试验

- 先读 study.json。choice 对应本次保留的 SIL 候选，参数副本见 selected/segmented_indi/A、B、C。保持三机分段滚转、俯仰 INDI 外环 P=5、10–20 m/s 动态舵效。俯仰控制器原始参数 35 / 0.7 / 4 Hz 指上一轮对比使用的虚拟参数。工程源码出厂默认值与这套基准有区别。
- profiles 下为试验时使用的参数。顺序为角速度比例 Kq、角加速度增量修正系数 Kα、升降舵命令低通频率。kacc.txt 只供桌面试验注入。飞控本来的修正系数是 0.7，最终保留 0.7，不增加新的 SD 参数或更改报文。两个 6 Hz 复核组只调整虚拟参数中的 Kq 与低通。其他文件用于记录筛选过程，部分激励组发生大幅振荡。
- 试验采用直通油门、三机独立空速、当前柔性模型和当前 10 ms 舵机延迟。这些是仿真参数，不代表实机放行。未覆盖传感器丢失、强扰动、其他机体或 50 Hz 旧舵机延迟。
- tables/conditions.csv 为每次时长、控制器、脚本、会话号与记录路径。脚本每项为“开始时间 s / 滚转角 ° / 俯仰角 ° / 油门”。probe 另叠加两个时段的内环输入，详见报告。steps.csv 是正常姿态闭环阶跃，probe.csv 为两个速度段的内环激励，checks.csv 记录 500 Hz 控制器限速限幅及 PWM 余量。dwell.csv 是高速各窗口统计。
- records/工况/组别 保留原始时序。tracking、segments 和 indi 为 50 Hz。response、elevator、aileron 和 schedule 为 500 Hz。schedule 的 V 为 200 Hz 采样保持后的空速，G 为瞬时舵效，ar/a 为俯仰角加速度目标/反馈，inc 为限速前增量，hat 是反演前的舵偏估计，rateHit / travelHit 为限速/限幅标志，u 是最终命令，qr / qf 为角速度目标/反馈，k 为 Kα，mode 为 0 正常、1 角加速度激励、2 角速度激励。CSV 使用秒、度、米和 PWM 微秒。
- air_1.bin 至 air_3.bin 为 14 列小端 float32。第一列为微秒时间，其他列按 schedule 的单机顺序，角度用弧度。sil.json 的 aborted 指最后的会话结束应答，脚本另核对周期数、提交数、错误列表、参数应答、三机退出掩码和数据长度。为避免诊断记录越界，每次试验不超过 50 s。
- reference 内有校正模型输入、飞控和试验节点相关源码、节点文件哈希。原始 MAT 与完整桌面构建保留在工程的 runs/pitch_indi_inner_work。归档包含独立复算数据和脚本，重新开展 SIL 需要原 CoFly-Autopilot 工程。

## 复算和重绘

测试环境为 Windows、Python 3.13.5、NumPy 2.4.6、Pillow 12.2.0、微软雅黑、Node.js 24.16.0、MATLAB / Simulink R2025b Update 5。建议在归档的副本中复算。原始 SHA-256 见 SHA256SUMS.txt。

```powershell
python -B code/analyse.py .
python -B code/plot.py records overview
python -B code/detail.py .
python -B code/three.py .
python -B code/viewer.py .
node code/check_viewer.cjs .
python -B code/report.py .
```

```matlab
addpath('code')
verifyPitchInner(pwd)
% 如果需要重绘 MATLAB 原图
exportPitchInner(pwd,fullfile(pwd,'original'),1:35)
verifyPitchInner(pwd)
```

## 在完整工程重跑

在 tools/teensy_hitl 目录执行。对应版本的三机 flexible 模型、飞控、桌面 SIL 及 build/sil/n3/parameters.tsv 需已构建好。将 code 中的脚本放在 calibration/pitch_indi_inner，归档放在 runs/pitch_indi_inner。使用新的空工作目录。运行期间占用桌面 SIL 节点，勿与其他三机 SIL 同时运行，结束时恢复原节点。

```powershell
$src = 'calibration/pitch_indi_inner'
$work = 'runs/pitch_inner_replay_work'
$compiler = 'C:/ProgramData/MATLAB/SupportPackages/R2025b/3P.instrset/mingw_w64.instrset/bin/g++.exe'
python -B "$src/profiles.py" runs/pitch_indi_inner/profiles/base $work
python -B "$src/build_inner.py" $compiler $work
```

```matlab
addpath('calibration/pitch_indi_inner')
w=fullfile(pwd,'runs','pitch_inner_replay_work');
tags=["base","acc90","acc50","rate22","rate28","fast","mix2","mix","f8","f10","m8","m6","m10","r6","r5","r4","q28f6"];
runInnerSil(w,tags,"probe")
runInnerSil(w,["base","r6","q28f6"],["slow","hold20","highStep","lowPair","challenge","roll20"])
```

```powershell
New-Item -ItemType Directory -Path runs/pitch_inner_replay
Copy-Item -LiteralPath runs/pitch_indi_inner/study.json -Destination runs/pitch_inner_replay
python -B calibration/pitch_indi_inner/analyse.py runs/pitch_inner_replay runs/pitch_inner_replay_work
```

把 code 和 README.md 拷贝到新结果目录，然后执行复算和重绘命令。study.json 中的结论文字基于本次 35 次记录，变更工况或代码后需对照新表格重写。诊断探针只存在于桌面测试节点，生产控制器没有注入输入。

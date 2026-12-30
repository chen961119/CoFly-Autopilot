# 三机柔性 SIL · 固定 PID 与俯仰 INDI 外环 3 / 5 对照

请解压全部内容后打开 Report.html。Viewer.html 也能单独离线打开，可点击图例隐藏曲线、切换飞机、拖选放大、输入精确的起止时间或双击恢复全程。original/ 每次仿真留存 MATLAB FIG 与等数据 PNG。overview/ 提供三方案叠图、局部放大及频谱。

## 本次变化

工程 src/control/pitch_indi/pitch_indi_controller.cpp 中 updateAttitude 的角度误差项由 3.0f 换成 5.0f。原始 P=3 的实现保存在 reference/p3，P=5 保存在 reference/p5。两组 INDI 共用完全一致的三份参数，切换 P 取决于编译的代码，单换 params.cfg 无法还原 P=3。固定 PID 与 INDI P=3 使用 P=3 编译版本，固定 PID 不调用 INDI。运行脚本退出时将桌面三机节点留在 P=5 编译版本。未烧录实体飞控，未改变默认俯仰控制器选择。

三机柔性模型已校正。使用上一轮三机分段滚转和俯仰 PID、选定的 INDI 参数。试验快照来自 12 月 23 日柔性 1 的派生设置，直通油门。姿态控制增益、舵机模型和上轮一致。三组同一工况使用相同脚本，空速由闭环实际产生。每组相同 10 ms 纯延迟，未测试旧 50 Hz PWM 或实机。仿真结果不能单独作为实飞依据。

## 数据

- tables/conditions.csv 中 schedule 的每项依次为起始时刻 s / 滚转角 ° / 俯仰角 ° / 油门比例，保持到下一条。偏航为零。虚拟参数在 profiles/pid、profiles/p3、profiles/p5。reference/manifest.json 保存源码、动态库和参数表校验值。logs/outer.log 为运行日志，项目路径已简写。
- records/工况/参数组 下 tracking 和 segments 为 50 Hz。response、aileron 和 elevator 为 500 Hz。indi 为 50 Hz 的两套 INDI 内部量，按 A/B/C 存目标 q、滤波 q、目标角加速度、测量角加速度、升降舵命令、估计舵偏、有效标志。角度、角速度、角加速度分别用度、度每秒、度每二次方秒。物理舵偏以初始配平为零，INDI 命令以控制器中立位为零。sil.json 的 aborted 为闭环结束时的终止应答标志。每机 commits 和 cycles 必须等于 500 × 时长。
- tables/metrics.csv 汇总 18 次闭环。俯仰误差从 1 s 起统计，q 峰值也从 1 s 起算。滚转误差和舵面峰值取全程。tail 列对 speed20 取 18–30 s，对其他工况取末 2 s。各原始 records 目录内的 metrics.csv 另含初始化时的 q 峰值，qStd 在原始表统一取末 2 s。
- steps.csv 按阶跃后 3 s 分析，包括 10%、90%、10% 到 90%、持续达到 90%、±5% 稳定时间和全部 90% 穿越时刻，均以 ms 为单位。持续判据要求至少包含末尾 0.3 s。不满足时保留空值。正反阶跃均按解码指令变化量计算。dwell.csv 为恒指令时段的频谱及波动，windows.csv 为宽 2 s、步长 1 s 的滑动窗。spectrum.csv 是 18–30 s 的逐机 q 幅值谱。board_metrics.csv 和 indi_checks.csv 为逐机指标与控制器核对。baseline_check.csv 记录本次 PID、P=3 结果与上批原始采样的逐文件一致性。
- 原始 MAT 及主机过程数据仍在本机 tools/teensy_hitl/runs/pitch_indi_outer_work。压缩包包含所用曲线的原始采样、原图和分析代码，不包含整个工程或二进制工具链。

## 离线复核

完整解压后在归档根目录执行。Python 3.13、NumPy、Pillow、Windows 微软雅黑。Node.js 用于检查交互控制，查看页面无需安装。MATLAB 图用 R2025b 导出。

    python -B code/analyse.py .
    python -B code/diagnostic.py .
    python -B code/plot.py records overview
    python -B code/detail.py .
    python -B code/focus.py .
    python -B code/viewer.py .
    node code/check_viewer.cjs .
    python -B code/report.py .

在 MATLAB 中切换至解压目录，运行以下命令可检查归档 FIG，并另存一份重新生成的原图。

    addpath('code')
    verifyPitchOuter(pwd)
    exportPitchOuter(pwd,fullfile(tempdir,'cofly_outer_figures'))

## 完整 SIL 重跑

需使用当前 CoFly-Autopilot 工程及配置好的三机柔性 SIL 环境。MATLAB R2025b、Simulink、64 位 Python、MATLAB MinGW C++17。归档移植时，code/runFlightTuningSil.m 对应 tools/teensy_hitl 下的入口，code 中其余脚本对应其子目录 calibration/pitch_indi_outer。build_outer.py 调用工程现有 host/sil/build.py，需要 P=5 的源文件。不要在其他桌面 SIL 会话运行时并行启动，程序会在每个工况中依次切换三机测试库。

从 tools/teensy_hitl 运行，下面使用本地结果目录作为输入。请给重跑使用一个新目录。试验时的 MinGW 路径如有变化请相应调整。

    python -B calibration/pitch_indi_outer/profiles.py runs/pitch_indi_outer/profiles/pid runs/outer_repeat_work
    python -B calibration/pitch_indi_outer/build_outer.py C:/ProgramData/MATLAB/SupportPackages/R2025b/3P.instrset/mingw_w64.instrset/bin/g++.exe runs/outer_repeat_work

MATLAB 当前目录为 tools/teensy_hitl，运行

    addpath('calibration/pitch_indi_outer')
    runOuterSil(fullfile(pwd,'runs','outer_repeat_work'))

整理结果时执行

    python -B calibration/pitch_indi_outer/analyse.py runs/outer_repeat runs/outer_repeat_work

最后把离线复核步骤的目录指向新结果，先运行 exportPitchOuter 生成 original，再生成报告。SHA256SUMS.txt 用于核对交付时的文件，重新生成图片、表格后散列值可能改变。

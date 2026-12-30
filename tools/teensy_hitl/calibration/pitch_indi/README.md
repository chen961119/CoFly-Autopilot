# 三机柔性模型的俯仰 INDI 整定与复核

先解压整个目录。Report.html 含条件、原图、对照及结论。Viewer.html 可单独离线打开，按 A/B/C 切换、框选时间、双击复位。图中 50 Hz 指令与分段量、500 Hz 模型输出均保存原始采样点。查看 MATLAB 图请双击 original 下的 FIG，或使用 openfig。结果图片均由同次运行的原始数值绘制，无曲线平滑。

## 固定参数

选定快照在 selected/segmented_pid 和 selected/segmented_indi，具体参数见 selected/README.md。SIL 固定 PID 快照与上次分段滚转定稿的三份文件逐字节一致。常用三机柔性默认参数在工程 tools/teensy_hitl/plants/flexible/params，保持俯仰 PID 及常用空速设置。试验快照沿用 12 月 23 日柔性 1 的派生设置，包括直通油门、偏航前馈和空速配置等差异。SIL 结果只针对试验快照。PID 快照中未启用的 INDI 估计延迟字段不生效。全部激活 INDI 的试验统一使用 10 ms，升降舵模型同样为 10 ms。

- 01–07 为 PID 和六组 INDI 筛选。08、09 为单变量补验，分别只改原始舵效、再改 Kq。10–19 按五组独立工况成对复核。仿真先后顺序以 logs 记录为准。
- tables/conditions.csv 的计划列按 起始时刻 s / 滚转角 ° / 俯仰角 ° / 油门 给出，每个数值保持到下一行指令，偏航均为零。实际指令看 tracking.csv。表内 session 是本次运行编号。
- records/工况/参数名 文件夹中，tracking.csv 和 segments.csv 为 50 Hz，response.csv、elevator.csv、aileron.csv 为 500 Hz。INDI 还包含 50 Hz 内部量 indi.csv，依次是时间、三机 q 目标、滤波 q、角加速度目标、实测角加速度、最终命令舵偏、估计舵偏、有效标志。角度、角速度、角加速度单位分别为度、度每秒、度每二次方秒。cmdE 与 hatE 是相对控制器中立位的值，图中的实际偏角以模型初始配平为零点。
- tables/metrics.csv 给出统一口径，board_metrics、steps、windows、dwell、indi_checks 提供逐机、阶跃、滑窗、驻留频谱、控制量核对。滑动窗宽 2 s、步长 1 s。metrics.csv 的 tail 列除 speed20 取 18–30 s 外均取末 2 s。各算例原始 metrics.csv 的 qPeak 含初始化，qStd 只取最后 2 s。报告复核表的 q 峰值从 1 s 起算，全程对比图中标注的绝对峰值包含初始化瞬态。
- reference/effectiveness.csv 为校正时的静态舵效表，使用 installed 行与 Gqe_spar 列。reference 中的控制器与模型是复核所需的关键文件快照，未包含整个工程、编译工具链和完整 MAT 工作目录。原工作目录为工程 tools/teensy_hitl/runs/pitch_indi_work。

## 离线复算

以下命令从解压目录运行。环境为 Python 3.13、NumPy、Pillow、Windows 微软雅黑，绘制 FIG 需要 MATLAB R2025b。查看 HTML 无需 MATLAB。Node.js 只用于自检交互脚本。

    python -B code/analyse.py .
    python -B code/diagnostic.py .
    python -B code/plot.py records overview
    python -B code/detail.py .
    python -B code/viewer.py .
    node code/check_viewer.cjs .
    python -B code/report.py .

MATLAB 中在解压目录执行下列命令，可在临时目录重新导出所有图，并检查归档图中的 570 条曲线。

    addpath('code')
    exportPitchIndi(pwd, fullfile(tempdir,'cofly_pitch_indi_figures'))
    verifyPitchIndi(pwd)

## 重新跑三机 SIL

需要同版本完整 CoFly-Autopilot 工程、可用的三机柔性 Simulink 工程、SIL 编译及 Python 环境。保持三机、校正模型及其原有构建流程。当前工程已带本次脚本，使用归档移植时把 code 中的 runFlightTuningSil.m 对应到 tools/teensy_hitl 下，其他脚本对应到 calibration/pitch_indi 下。勿在其他 SIL 正在运行时并行启动。

在 tools/teensy_hitl 下，先将解压路径记作 RESULT。用一个新的工作目录和归档的 profiles/pid 生成全部 27 份三机虚拟参数。若使用本机已归档结果，下面路径可直接使用。

    python -B calibration/pitch_indi/profiles.py runs/pitch_indi/profiles/pid runs/pitch_indi_repeat

然后在 MATLAB 进入 tools/teensy_hitl，依次运行

    addpath('calibration/pitch_indi')
    w = fullfile(pwd,'runs','pitch_indi_repeat')
    runPitchIndi(w)
    validatePitchIndi(w)
    checkPitchIndi(w)

重算新数据时，在新的结果目录放入 selected.txt，内容为 filter4，再执行

    python -B calibration/pitch_indi/analyse.py runs/pitch_indi_repeat_result runs/pitch_indi_repeat

再按上面的离线复算步骤指向新目录并生成 FIG。使用完整工作目录对照会核验每次会话的三机 SIL 文件与 MAT 文件。SHA256SUMS.txt 用于核对原始归档，复算重写图片或表格后文件散列可能改变。

本批次使用相同的三机姿态及油门脚本，控制器差异会改变实际速度轨迹。结果只覆盖这些 SIL 工况，未做实飞验证或写入实机。

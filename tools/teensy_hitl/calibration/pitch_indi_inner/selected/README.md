# 三机俯仰 INDI 内环候选

segmented_indi 下 A、B、C 子目录保存本轮通过三机柔性 SIL 测试的虚拟参数。对应 study.json 中的 q28f6，与基准组相比只改 indi_pitch_q_gain 从 35 到 28、indi_pitch_cmd_lpf_fc_hz 从 4 到 6。角加速度修正系数沿用飞控的 0.7，参考舵效 −275.768 s⁻²，15 m/s 为参考空速，10–20 m/s 内按空速平方计算。分段滚转与俯仰外环不变。

这套文件为直通油门的三机仿真设置。原 PID 参数和工程默认控制器均保留。试验使用每机本地有效空速，未验证实机传感器与旧舵机延迟。原始曲线见 runs/pitch_indi_inner 下的 Report.html 和 Viewer.html。

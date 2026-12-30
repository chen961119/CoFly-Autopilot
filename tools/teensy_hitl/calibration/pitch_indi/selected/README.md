# 三机柔性 SIL 参数快照

本目录保存与实验逐字节一致的虚拟参数。两组沿用 12 月 23 日柔性 1 直通油门设置，关闭空速控制。不要将目录当作飞行放行配置。常用柔性模型默认参数在 tools/teensy_hitl/plants/flexible/params，保留默认空速控制设置与俯仰 PID。

- segmented_pid 为固定基线。三机均为分段滚转，外环 P 7.5、I 0，内环 P 0.18、I 0.035、D 0.0002、FF 0.1375。俯仰 PID 外环 P 5、I 0，内环 P 0.2、I 0.3、D 0，FF 按 A/B/C 为 0.5729578、0.5729578、0.5。两轴 B_loop 为 1。
- segmented_indi 为独立的俯仰 INDI 候选。滚转完全相同。启用 pitch_controller=1 后俯仰使用代码内独立外环 3 /s 与目标导数前馈，舵效 −275.768 /s²、Kq 35 /s、舵偏指令低通 4 Hz。升降舵估计延迟 10 ms、时间常数 15 ms，模型与估计器一致。俯仰 PID 增益原值保留，未参与反演。

运行脚本参见上级目录。结果见 tools/teensy_hitl/runs/pitch_indi/Report.html。

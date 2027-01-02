# CoFly 三机台架测试脚本提示词

配套[三机测试大纲](three-board-bench.md)与[现场记录表](three-board-bench-record.csv)。本轮只做实板测试。下面的命令行是建议接口，实际进度以仓库中的脚本和实测记录为准。

## 如何推进

- 在同一对话中说“开始 P0”，之后说“继续 P1”直到“继续 P8”，也可以在阶段完成后只说“下一阶段”。不必重复粘贴提示词。P 是执行阶段，T 是记录表用例，不需要另报 T 编号。
- 如果正在等待接线、拨杆或重启，说“已完成”或“继续”就接着当前步骤。阶段完成后再进入下一阶段。说“重测 P3”可保留旧证据另开一轮。
- 新对话可以说“按 docs/three-board-bench-prompts.md 继续 P3，只做实板测试”。先读取已有记录和上次结论，复用已确认的端口和参数。端口变化时重新核对板号。

| 阶段 | 要准备的设备或动作 |
|---|---|
| P0 | 先接 A 的 USB，释放地面站占用的串口。可先列端口，确认身份后逐板登记 B/C |
| P1 | 各板单独接入，按本轮要求热重启 3 次，打开时序诊断 |
| P2 | A 接收机和遥控器，按提示动杆、切换模式 |
| P3 | 接 A+B、A+C、三板，按提示做左右识别和单板重启 |
| P4 | A 的 USB 与数传，按提示重连 |
| P5 | 测试 SD 卡、读卡器，核对实板参数、文件与日志 |
| P6 | 测空速采集和控制。未接时验证无周期采集和基础油门直通 |
| P7 | 追踪固件和测试卡，采集实板调度时间轴 |
| P8 | 普通固件做三机长稳，汇总各阶段证据与复原情况 |

## 共同要求

```text
每次只推进用户指定的 P 阶段。直接实现或复用本阶段脚本，然后按大纲做实板采集、分析和记录。不安排离线自测、合成数据、模拟串口、软件回放、SIL 或 HIL。只分析实际飞控产生的串口记录、SD 文件和调度追踪。没有接板时可以完成实现和端口枚举，说明需要的现场操作，未采到的数据保留未测。

每次需要人工配合时只提示下一组操作，说明目标板、预期状态和停止条件。阶段结束后记录完成度、原始证据路径、待复测项和下一阶段编号。复用同一轮实测证据，不重复要求接线或采集。P0～P8 的当前阶段、端口与上次结论写入 build/board_bench/progress.md，供后续继续。

目标是给 CoFly 的 free_rtos 实飞固件做三板台架验证。先核对当前分支、工作区差异、实际协议和已有工具，保留用户未提交修改。默认把新工具放在 tools/testing/board_bench/，Python 3，Windows PowerShell 可用，优先标准库和 pyserial。入口建议 python -m tools.testing.board_bench。不要为完成测试改飞控控制逻辑、遥测格式或地面站行为。若源码和大纲冲突，指出具体文件和差异。

板号 A=1、B=2、C=3，端口映射由用户显式选择。USB 默认 921600，X6 默认 115200 8N1。使用 --live 和已明确的端口连接真板，不扫描后逐个试发。默认只读，板号、配置和锁定状态先核对。无新鲜状态、失锁、身份冲突时停止测试动作，保留被动记录和原因。不要自动写参数、发解锁、重启、标定、刷机、绑定映射或控制执行器。独立记录脚本重连时不自动发 PARAM READ/SET。记录脚本仅在操作者要求时发起单次完整读表。地面站自身的自动读表按 P4 单独验证。未确认写入禁止自动重试。由人操作的步骤提供提示及时间标记，事件发生时间和操作提示时间分开保存。

统一支持 --help、实时采集或真板记录分析、Ctrl+C 收尾。输出 build/board_bench/<run_id>/，目录冲突时新建，禁止覆盖原始证据。manifest.json 记录版本、Git HEAD、工作区状态、脚本版本、设备、端口、固件文件 SHA-256、采样配置、UTC 起点、来源和工况。区分“本地文件哈希”和“确认烧录的版本”。events.jsonl 至少含单调时间戳、端口、会话、板号、方向、类型、原始位置和解析结果，另存原始收发字节、markers.csv、metrics.csv、report.md。敏感的本地路径和设备序列号不需写入对外报告。

每个断言给出通过、失败、证据不足或未测，并附实际值、期望、时间窗、原始文件和行号或字节偏移。缺少设备或诊断数据时列出未测范围。交付脚本、实际使用的命令、实测结果、异常与恢复情况。没有真实设备运行记录时明确写“尚未实板验证”。
```

## P0　端口辨认与通用记录器 · T00

```text
实现 probe、capture 和现场标记功能，先支持 A 单板，再支持 A/B/C 并发、A 的 USB 与 X6 同时记录。建议接口为 probe --list、capture --live --port A=COM7 --port B=COM8 --port C=COM9 --port A-X6=COM12 --seconds 60。端口号仅作示例。--list 只列可用端口和元数据。处理端口占用、端口消失、重连后板号改变和同一飞机两条合法链路。支持仅某一端口断开，其余继续采集。

核对 src/telemetry/ground_station_service.cpp、src/telemetry/telemetry.cpp、tools/ground_station/protocol.py 和 station_protocol.py。按 LF 分行，保留 CRLF、分片、粘包、乱码和超长行证据。协议行复用 parse_reply 和 decode_fields，另行解析 dt:、[AIRSPEED]、启动文字，不要只经过会忽略非协议行的 ReplyFramer。串口读取线程按端口独立，解析和写盘不得阻塞其他端口，队列溢出要报告。

首连按顺序发送 GCS CAPS <id>、GCS CONFIG <id>、GCS DATA <id>、GCS TIMES <id>，一条一行。非零请求 ID 由程序生成，按端口、会话、ID 和类型关联回复。ID 0 单独分发主动流与存储通知。正常采集依赖主动流，TIMES 低频可配，默认 1 Hz。避免再轮询一遍 DATA/CONFIG。参数快照仅限主动的一次 --read-params，核对 BEGIN 声明、VALUE 唯一名称和 END 条数。断线清理旧半包，不把上次回复归到新会话。额外支持导入地面站“记录全部接收”生成的纯 RX .log，用板载 ms 和原文件字节偏移保留顺序。该文件无主机时间戳和 TX，禁止据此伪造往返时间和发包结论。在真实端口完成首次采集，保存每个设备的身份、锁定状态和原始数据。遇到重复绑定、迟到回复或未配置板时明确报告。
```

## P1　单板时序与健康检查 · T01、T08

```text
基于 P0 增加 timing。读取 src/telemetry/debug_print.cpp、src/system/flight_clock.cpp、src/tasks/freertos.cpp、src/tasks/scheduler.h 和 src/telemetry/diagnostic_frame.h。记录原值并打开 usb_loop_rate_debug，或用仅开启相同时序打印的临时固件。结束后恢复原设置或普通发布版。每次热重启核对 USB 设备、板号、锁定和板载时钟，带卡时核对 SD 挂载。解析所有 dt: 诊断字段，兼容字段顺序变化、斜线分组、可选追踪字段和旧固件缺字段。诊断行可能整条被丢弃，不能把缺行当作计数为零。保留原始行和取样跨度。

按端口、启动、模式和人工工况分段，用累计计数差计算 10 秒滑窗及全段频率。处理 uint32 回绕和重启，依据设备 ms、重连、其他计数和电脑单调时间交叉判断。不能直接用 10 Hz 诊断行数当飞控频率。分别给出 gyr/acc/pub、air_read/air、sbus_rx、manual/stabilize/cycles、rx/tx 分支、missed、imu_missed、fifo_reset、execution_gt_1ms、log_drops、log_write_errors。max_* 和 stack_words 取历史峰值或最小余量，解析括号中的任务名，不把未创建任务的 0 当溢栈。intervals_ge_2ms 不能当漏周期。

用大纲第 3 节作为可配置初筛标准。只有稳定增稳时才期望 cycles 接近 500 Hz。三机构型 A 单独上电未接两翼时，左右状态接收计数应保持为 0。B/C 空速控制更新为 0 合理。按 T01 实测。遇到复位、计数回绕、缺诊断或模式变化时分段分析。输出每板统计和首次异常附近原始行。
```

## P2　遥控、模式和控制器切换 · T02

```text
增加 radio。根据 src/radio/radio_comm.cpp、src/system/frame_rx.cpp、src/tasks/control_task.cpp、src/control/control_pipeline.cpp、src/parameters/radio_tuning.cpp、src/mixer/actuators/actuator_output.cpp 编写分步人工操作向导及实板记录分析。先记录每个开关的实际用途，不假设 CH5 一定是模式。提示中立、逐通道正负动作、回中、手动与增稳互切、停发、恢复。对照时序诊断、DATA、TIMES、原始 CSV 和操作标记。让用户用地面站或原有映射切换，脚本不自行下发。

输出原始通道和归一化范围、SBUS 帧率、手动和增稳增量、模式响应的可观测区间、油门保持和积分是否出现明显残留。遥控关机区分持续保持帧、报告失效和真正停帧；无法仅据 DATA 判断帧标志时保留“不确定”。核对 sbus_lost_frames 增量。无可控 SBUS 信号源时，指定标志组合的精确验证标未测。锁定下观察逻辑输出，物理通道保持 trim。按需扩展锁定绑定与配置切换的实测分析。测试首帧前、正常直通、保持发帧、250 ms 超时、上电无接收机、恢复和失效期间多次切换。
```

## P3　三机拓扑、双向帧率及故障恢复 · T03～T05

```text
增加 links，优先支持只有 A 的采集，再支持三端口对照。读取 src/links/README.md、interaircraft_common.cpp、interaircraft_comm.h、src/control/control_snapshots.cpp、src/logger/flight_service_sample.cpp、src/telemetry/ground_station_service.cpp。按 A+B、A+C、全连接、B 重启、C 重启、A 重启、可选受控信号中断建立独立工况。提示用户在地面站手动执行单板重启，脚本不发 REBOOT。重启目标板分段，其他板的窗口必须延续。用 B 单独倾斜和 C 单独倾斜的标记核对方向与左右接线。CONFIG 的角度是度，CSV 的 att 和 wingAttitude 是弧度。

比较 B/C 的 tx(state/L/R)[0] 与 A 的 rx(L/R/P)[0/1]，A 的 tx(state/L/R)[1/2] 与 B/C 的 rx(L/R/P)[2]。按重叠窗口归一化，不把窗口偏差、快照覆盖或接收数差直接叫丢包。手动下行跟 A 实际混控，B/C 本地处理仍随各自 IMU。用已知的单翼倾斜动作和 A 的 SD 日志核对等效滚转角，首次收齐左右有效状态前应为 0，收齐后应随动作变化。已齐备后观察断侧时间保持、超过 1000 ms 的新鲜标志、另一侧更新和恢复。B/C 在上级中断期间 parent_ms 不增长，不能把本机姿态补偿引起的舵量变化误判为新命令。

输出两条方向明确的链路表、事件时间线、恢复时间区间。首次判定需有冷启动证据或足够的历史，半途接入不得假设此前没收齐。只有 A 时，将从机实际接收、从机保持上级命令判为证据不足。按 T03～T05 依次测单侧冷启动、三机正常运行和各板重启。用实测数据识别左右接反、短中断、接收覆盖与不同步时钟。给出不能直接测单向延迟的原因。
```

## P4　USB、数传与命令完整性 · T06

```text
增加 telemetry。复用地面站 telemetry_monitor.py、protocol.py、station_protocol.py、x6_link.py 和 x6_protocol.py，并对照 src/telemetry/telemetry.cpp、src/system/frame_rx.cpp、src/parameters/parameter_service.cpp。分别执行 USB 基线、X6 基线、双链路、一次人工刷新期间、长诊断压力和断线重连分析。脚本和地面站不能争用同一串口。主动流的 seq 是每条链路四类帧共享的序列，跨类型合并再算缺口，按会话重置，处理回绕。分类型给出频率、最长静默、LINK.config_hz/stalls/skipped，按需每秒一次 GCS PING <id> 0，输出 RTT P50/P95/最大值、样本数和超时。USB 正常 HEARTBEAT/DATA/CONFIG/LINK 各为 1/5/2/1 Hz，X6 心跳 1 Hz，DATA、CONFIG、LINK 正常分别为 10、10、5 Hz，读表或拥堵时分别为 2.5、2.5、1.25 Hz。使用主动帧统计频率，单独统计查询回复。核对最后一次拥堵提示后 5 秒、读参也结束时是否恢复。调试文字仅走 USB。区分 RF 或串口静默、COM 消失、板载重启、事务超时和 USB 正常 CONFIG 降频。没有底层证据时不推断 RF 原因。

先用只读 GCS CAPS 测拆包、LF 前无响应、补齐后仅一次回复、USB 中途断开后半行不跨会话。通过地面站实际发送记录核对首次连接自动读一次，意外断线保留最后完整快照，USB 已有表或 X6 命中缓存时恢复后自动发一次 PARAM READ。X6 缓存缺失时等手动刷新，手动断开后清空并停止重连。只有 RX 记录时判证据不足。另出可选的“已收完整写命令后断线”人工步骤，使用锁定、原值已备份、可恢复的调试参数，由人操作并回读复原。禁止脚本自动发 SET。主机 write 成功不代表飞控已收全，缺 ACK 只能判待核对，无法从实板记录区分的内部队列状态标为证据不足。不得自动重发。测试日志需要展示重连后旧回复、请求 ID 复用和多客户端互不串线。
```

## P5　参数、SD 卡和实板 CSV 核查 · T04、T07

```text
增加 storage 和 csv-check。先读取 tools/ground_station/PARAMETER_PROTOCOL.md、tools/ground_station/parameter_file.py、src/tasks/logger_task.cpp、src/logger/flight_service_sample.cpp、src/storage/flight_log.cpp 和 src/logger/flight_service_sample.h。只读导入指定的读卡器目录或已复制的测试目录，不遍历其他盘。按板号和工况归档原件副本及 SHA-256。覆盖一张卡轮用，以及三板各自有卡。只比较明确为同一板、同一启动、已关闭的同一份 datalogNNN.csv，不能按 NNN 猜跨板对应关系。

区分 SET 的 RAM 接受、PENDING、异步 STORAGE、失败、手动读回和重启恢复。STORAGE 通知按介质合并，不直接绑定某个 SET。对参数备份列出变化及未恢复项，保留 EEPROM 和 SD 区别。识别无卡、仅 RAM、SD 文件会话暂停写日志。检查 CSV 表头、列数、截断、NaN/Inf、重复或倒退时间、回绕、间隔分布。current_time 单位为微秒，dt 单位秒，dt 是控制周期，不能当 50 Hz 日志间隔。用相邻 current_time 差估算记录速率，注明快照选择和抖动。实飞日志可能没有独立锁定列，按同板串口锁定证据和已知 trim 比对 ActuatorOutput[0..4]，另列 commands.local.*。只在可证明属于同拍的记录检查角度关系。诊断与 SD 无法对齐时不硬配。检查实际文件有无半行、缺列、同名不同板、时间回绕、有意暂停和参数未复原。
```

## P6　200 Hz 空速采集和 50 Hz 闭环 · T08

```text
增加 airspeed。核对 src/tasks/freertos.cpp、src/tasks/air_sensor_task.cpp、src/air_sensor/airspeed_sampling.cpp、src/air_sensor/airspeed_filter.h、src/airspeed/throttle_controller.cpp、src/sensors/sensor_processing.cpp 和 src/tasks/airspeed_task.cpp。按传感器未接、已接未校零、正常、运行中校零、失效后恢复五种情况生成检查项。对齐诊断 air_read/air、TIMES.airspeed_ms、[AIRSPEED] 的 rx/read_ok/status/reads/failed、日志中的原始 airspeed、targets.throttle 和 throttleControlOutput.*。上电未检测到时核对 aux.air=0、air_read 和 air 均不增长。检测到后正常 10 秒约 2000 次读取尝试、主机约 500 次控制处理。不要把读取次数当作有效次数，校零阶段另算。

区分有效零空速和无效样本。验证直通、近零杆、闭环、首个有效发布恢复、积分重置和下次累积的可见证据。检查 PI 时使用实际参数和发布间隔，不用 5 ms 代替 20 ms。真实 50 Hz 日志可能丢失中间状态，不能据此复原 200 Hz 的每个样本，不能精确观察的项目标证据不足。无法从板上数据区分的中间采样故障标记为证据不足。没有空速计时仍交付无效输入工况和调度统计，禁止自动更改控速开关。
```

## P7　FreeRTOS 时间轴与优先级验证 · T09

```text
增加 trace-check。优先支持 tools/testing/rtos_trace/index.html 导出的激活 CSV，对照 tools/testing/rtos_trace/README.md、trace.js、check_trace.js，必要时复用已有 CFT1 解码器。无需改固件。列出操作员按 COFLY_RTOS_TRACE=1 构建普通版、记录、锁定打开 SD 文件会话停止、下载、恢复普通版的步骤。解析任务创建、结束、首次切入、等待、运行、总耗时、被切出片段与缺口。显示样本数、P50/P95/P99/最大值以及最差原始记录位置，剔除 complete=0 与缺口，另列其数量。

按正常手动、增稳、三机负载、校零、参数写入分段。检查 IMUSensor 约 2 ms、Logger 约 20 ms。启动时检测到空速计时，检查 AirspeedSensor 约 5 ms、主机 AirspeedBasedControl 约 20 ms。用可见的激活先后检查 Radio→FlightMgr 更新输入、IMUSensor→ImuBasedControl→Mixer（手动和增稳）、AirspeedSensor→AirspeedBasedControl。AirspeedBasedControl 不独立触发 Mixer。检查创建优先级和非周期任务阻塞，考虑通知合并、任务名截断、同优先级切换、启动等待和不同机型未创建的任务。没有事件关联 ID 时只给候选关联及歧义，不能把相邻事件当作因果证据。比较普通版与追踪版的 missed、imu_missed、log_drops、trace_drops，禁止用这份追踪反推精确 ISR 时长或真实 PWM 波形。
```

## P8　长稳、汇总及回归对比 · T09

```text
先按 T09 在普通固件上完成 30 分钟三机长稳采集，已有同配置的本轮完整记录可复用。增加 report，读取实板工况目录，生成一份中文 HTML 报告和 Markdown 摘要。首屏按 T00～T09 展示板号、工况、持续时间、四类结论与最先异常。给操作者可执行的复测建议。每项可追溯到原始文件及窗口。显示控制和链路频率趋势、最长断流、未计划复位、最小剩余栈、卡错误与参数恢复情况。保留断线空白，禁止插值隐藏异常。报告仅纳入本轮实板证据。缺项显示未测，不把未测并入通过率分母。

若用户另提供 master 和 free_rtos 两套实板记录，再做可选的配对对比。要求相同板号与接线、参数、测试动作、观测窗口、日志与诊断负载。先列兼容性差异，不能把不同协议、单位、触发机制或日志频率下的计数直接相减。两套固件需分轮测，不混刷互联，不自动切换分支或烧录。仅有当前分支时输出本版基线即可。最后检查是否遗留开启的调试开关、测试映射、未核实写入或追踪固件。发现缺失原始记录时，逐项标记证据不足。
```

## 只分析已有实板记录

```text
请按 docs/three-board-bench.md 分析我给出的实板记录目录，先列实际找到的板号、文件、时间覆盖和能验证的用例。优先使用仓库已有工具，只读取实板原始数据，原件保留不动。不连接飞控，不下发命令。区分前后两次启动和不同板的时钟，逐项列出实际值、对应原始证据、判定与原因。最后给我最值得重测的三项、每项的最短复现步骤，以及需要新增的观测量。不要把缺失记录填成正常值。
```

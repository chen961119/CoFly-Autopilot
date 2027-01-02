# CoFly 三板实测记录器

用于[三机台架大纲](../../../docs/three-board-bench.md)的 P0 / T00。从仓库根目录运行，使用 Python 3.10+ 和 pyserial。下列端口为示例，必须先核对实物和实际端口。`probe` 只枚举设备。`capture` 只打开明确指定的端口。

```powershell
$python = "tools/ground_station/.venv/Scripts/python.exe"
& $python -B -X utf8 -m tools.testing.board_bench probe --list
& $python -B -X utf8 -m tools.testing.board_bench capture --help
```

## 单板辨认

先按大纲隔离动力。由操作者确认刚刷入的 `teensy41` 发布版、目标板和串口，释放地面站或其他监视器的串口占用。先单独确认 A，完成后再单独确认 B 和 C。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --port A=COM7 --seconds 30 --firmware-source "操作者确认本次使用 teensy41 发布版"
```

- 仅在烧录记录明确对应同一文件时传 `--flashed-sha256`。`manifest.json` 另存本地 `.pio/build/teensy41/firmware.hex` 的哈希。`CAPS.version` 仅标识协议。
- 连接先按序查询 `CAPS`、`CONFIG`、`DATA`、`TIMES`。以后只查询 `TIMES`，默认 1 Hz，可用 `--times-hz 0` 关闭后续查询。其余依赖主动流。
- 期望 `count=3`，`config_valid=1`，A/B/C 对应 ID 1/2/3，只有 A 是主机。检查所有有效 `DATA` 的 `locked=1`。身份冲突、失锁、响应超时或状态不再更新时，受影响的链路停止查询并保留被动记录。发现异常可按 Ctrl+C 收尾。
- 仅在操作者主动要求一次完整刷新时添加 `--read-params`。首次握手和状态检查通过后每板最多读一次。A 同时有 USB 与 X6 时只走 USB。断线后重开同一端口，新会话重新核对身份，不再读参数。无写参数、解锁、标定、重启或烧录功能。
- `--prompt "保持锁定"` 会记一条提示。在交互终端输入以 `?` 开头的提示或直接输入实际观察的事件并回车，两者分开写入 `markers.csv`。时间是人工标记时刻。

## 多链路与实板原始记录

标记为 `-X6` 的端口自动识别二进制 v2 或旧文本帧。二进制模式按零字节划分原始帧，检查 COBS、长度和 CRC16。手动读表复用地面站参数定义缓存。原始定义帧和批量值帧以 PROGRESS 记录，整表校验通过后才提交 VALUE 及 END。VALUE 的偏移指向提交该快照的最后一帧，逐包取证请查看 PROGRESS 和 RX 原件。直接导入只有接收数据的日志时，缺少请求上下文，不能重建参数事务。

确认各板和线束后，可同时记录多路。USB 为 921600，X6 为 115200，均 8N1。相同角色重复绑定和一个端口多次绑定会被拒绝。每条链路有独立的串口读取线程、队列与解析线程。若设备被替换，重新确认映射再开始新一轮。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --port A=COM7 --port B=COM8 --port C=COM9 --port A-X6=COM12 --seconds 60 --condition "三板与 A 数传"
& $python -B -X utf8 -m tools.testing.board_bench import-rx --label A "实板记录.log"
```

每轮在 `build/board_bench/` 下新建目录。先读 `report.md` 和 `metrics.csv`，再按 `events.jsonl` 的行号、`raw` 文件名和从 0 起算的 `offset`、`length` 定位原始字节。`elapsed_ns` 按主机单调时钟记录，接收行取包含行尾 LF 的串口读取时刻。不同端口应按该字段比较，写入文件的行序不代表跨端口到达先后。中途断开后未完成的行不会跨会话拼接。出现 `OVERFLOW` 时按丢失字节数报告缺口。

地面站“记录全部接收”导入只复制 RX 字节，`offset` 对应源文件字节位置。保留板上 `ms` 与原始顺序，主机采集时间为空，无法推断发送时间或往返延迟。`manifest.json` 记录的是导入操作时间和本地工作区。对外分享时注意本地清单包含设备信息。

全程进度记录在 `build/board_bench/progress.md`。报告只判断记录能直接支持的观测项。固件烧录来源、已有备份、标定与 SD 内容仍需按现场证据单独登记。

## P1 时序与刷机后的 SD 检查

先核对单板 USB、身份和锁定。使用已启用 `usb_loop_rate_debug` 的固件时，记录原值并在测试后恢复。也可单独构建一份仅开启已有时序打印的临时固件，保持持久化参数不变，测试后恢复普通版。以下命令不会烧录或更改参数。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --port C=COM5 --timing --check-sd --seconds 70 --condition "C 单板，刷后热重启"
& $python -B -X utf8 -m tools.testing.board_bench timing "build/board_bench/<实板采集目录>" --tolerance 0.05
```

- `--check-sd` 仅对 USB 首次握手成功后执行一次。锁定时以 `SD LIST` 打开根目录，收到 `SD_BEGIN` 后立即发 `SD CANCEL` 退出。会短暂停止日志，不读目录项。成功可证明根目录能打开。卡内其他文件和日志内容需要另查。无卡与挂载失败都可能得到 `NO_SD`。
- `--timing` 对实板采集生成 `timing.md`、`timing.csv`。用 `timing` 子命令可重新分析该次记录并保留先前报告。单板和多机共用时序判据，旧命令行仍可带 `--linked`。不对地面站纯 RX 文件推算主机采集时刻。
- 按会话、模式和现场事件分段。计数差用板载时间或主机单调时钟的实测跨度换算。滑窗长约 10 秒，步长约 1 秒。未创建的任务单列。低频诊断缺行和真实采样漏次分开记录。
- 本轮 P1 每板热重启三次，分别登记刷机重启与软件重启。未实际断电时不报告冷启动结论。姿态轴向和回平需记录实物动作。

## P3 机间通讯

根据**实际连接的飞机**选择 `--links AB`、`AC` 或 `ABC`。可只记录 A，或显式指定其他观测口。USB 用板号，X6 用板号加 `-X6`，同一块板只选一个记录口。地面站人工重启使用单独的空闲端口。以下 COM 号仅为示例。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --links AB --port A=COM4 --times-hz 4 --seconds 70 --condition "A+B 单侧启动"
& $python -B -X utf8 -m tools.testing.board_bench capture --live --links ABC --port A=COM4 --port B-X6=COM10 --seconds 310 --condition "三机增稳"
& $python -B -X utf8 -m tools.testing.board_bench capture --live --links ABC --port A=COM4 --restart B --times-hz 5 --seconds 120 --condition "地面站单独重启 B"
& $python -B -X utf8 -m tools.testing.board_bench links "build/board_bench/<实板采集目录>" --start 85 --end 395
& $python -B -X utf8 -m tools.testing.board_bench links "build/board_bench/<实板采集目录>" --flight-csv "本次启动的 A 板日志.csv"
```

- `--restart` 只标记人工重启的目标。先确认身份、锁定和稳定基线。重启后至少继续观察 30 秒。复位前后的串口会话分别计算，未重启板连续记录。整个系统一同断电不能验证单侧中断。
- `links.md` 记录各段收发、模式和有效标志。`links.csv` 保存全段和滑窗统计。`links-timeline.csv` 保留提示、实测信号变化和观察到的停顿。动作标记根据 CONFIG 与起始值之差超过 8°、回到 3° 内提取，供定位波形，需和人工动作核对。重复分析使用新文件名。
- 只验证所测方向。A 的发送成功不证明 B/C 已收到。不同板按主机时间取重叠区间，分母各用自身有效观测时长。板载时间戳只在本板内比较。诊断的 rx_drop 同时计入快照覆盖和串口接收异常。缺少时序打印时仍可用 TIMES 和 CONFIG 核对方向与中断，不能从查询条数推断帧率。
- `--start` 和 `--end` 只裁剪 USB 或数传的主机记录。可选的 `--flight-csv` 使用本次启动的 A 板日志，保留整段板载时间，报告首个非零滚转角、相对角峰值和输出范围。不会把零角度判成无效帧。取文件前段时只统计完整行。

## P4 数传基线

用同一块 A 板分别录制 USB、X6 和双链路。先确认实际端口和锁定。使用 `--ping` 后，握手结束便以设定频率发送只读 PING，拥堵标志固定为 0。单次 PING 超时会记录为现场事件，后续测量使用新请求编号。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --ping --port A=COM4 --port A-X6=COM9 --seconds 304 --condition "A 双链路基线"
& $python -B -X utf8 -m tools.testing.board_bench telemetry "build/board_bench/<实板采集目录>"
```

汇总保存为 `telemetry.json`。各会话从打开后的第 2 秒起统计主动消息，按共享消息序号计算缺口，按电脑时钟统计频率、最大到达间隔及 PING 往返。链路带宽字段仅计有效主动消息，附带回复和无线协议开销另计。

## P5 参数与 SD

`capture --storage` 标记 P5。根据操作者授权在各检查点加 `--read-params` 留存一次完整参数表。确认无卡的独立工况加 `--check-sd --expect-no-sd`。无卡时应收到 NO_SD 且保持锁定。保存通知按介质合并，核对修改值需要结合 PENDING、SAVED、重启读回和最终复原的各次参数快照。

先确认同板串口、当前日志编号和前一次启动的已关闭日志。下例中的 13、12 和盘符仅示范参数用法。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench storage --live --port A=COM4 --reference $confirmedRun --active 13 --closed 12 --seconds 62 --condition "A 原卡，012 为第一次热重启，013 为第二次"
& $python -B -X utf8 -m tools.testing.board_bench csv-check E:\datalog012.csv --board A --condition "A 原卡，第一次热重启" --compare $downloadRun --params $restoredSnapshot --baseline $originalSnapshot --config E:\params.cfg
```

`--reference` 是登记同一块板 USB 身份的采集目录，`--compare` 是对应的 storage 目录。下载检查每块偏移、长度、CRC32 和整文件 CRC32，退出后核对当前文件增长及已关闭文件大小稳定。结果在 storage.json。更换卡前断电。只用明确指向原卡或其只读副本的路径，禁止按编号跨板猜测。csv-check 归档指定文件，核对 SHA-256、时间间隔、回绕、列数、非有限值、行尾和逻辑指令，结果在 csv-check.json。参数路径使用采集生成的 *.parameters.json。配平比对仅是数值对照，锁定须看同一启动的串口记录。超过 30 ms 的样本间隔仅作定位，应结合 SD 文件会话判断。

## P6 空速

```powershell
& $python -B -X utf8 -m tools.testing.board_bench capture --live --airspeed --port A=COM4 --seconds 66 --times-hz 4 --condition "A 无空速计"
& $python -B -X utf8 -m tools.testing.board_bench airspeed $run --session A-001 --flight-csv $sameBootLog
```

仅分析指定会话，附带日志须来自同一块板的同一次启动。无法确认时省略 `--flight-csv`。结果在 airspeed-会话名.json。缺少诊断的区段显示 null。air_read 是读取尝试，air 是完成的处理，均非传感器有效帧数。无传感器时结合 aux.air 和 TIMES 判断。开启控速且有有效非零杆量时才能验证反馈失效后的基础油门直通。正常采集、校零、失效及恢复应分段观测，50 Hz 日志不能还原全部采集过程。

USB 诊断的 `stack_words` 保持原来的 14 项顺序。时序与空速报告将旧字段 `airSensor`、`imu`、`control`、`speed` 分别显示为 `AirspeedSensor`、`IMUSensor`、`ImuBasedControl`、`AirspeedBasedControl`。原始记录保留采集时的字段名。

## P7 实板调度追踪

1. 在普通版记录相同接线、模式、调试输出和参数操作下的诊断计数。保留发布版 HEX 和 SHA-256，记录原参数、板号、锁定状态及测试卡上的文件名。
2. 保持动力隔离，使用 A 的测试卡。按[追踪说明](../rtos_trace/README.md)单独构建 `teensy41`。可在独立的构建副本里给全局 build_flags 追加 `-D COFLY_RTOS_TRACE=1`，使内核和应用同时启用追踪，日常配置保持默认 0。
3. 核对目标板并烧录，启动后记录 30～60 秒。期间不要打开 SD 文件或执行 `--check-sd`。结束前确认锁定、参数已保存。首次有效的 USB SD LIST 或 OPEN 会结束追踪。下载新建的 traceNNN.bin，校验文件并退出文件会话。
4. 恢复临时开关和原模式，刷回已留档的普通版，复核锁定、模式、诊断开关和日志增长。先留存原始文件再分析。

```powershell
& $python -B -X utf8 -m tools.testing.board_bench trace-check $traceBin --condition "A 三机全程"
& $python -B -X utf8 -m tools.testing.board_bench trace-check $activationCsv --start 3 --end 20 --condition "A 三机增稳"
```

命令只读本地实板文件。`--out` 指定新目录。二进制输入通过 Node.js 调用原时间轴解码器，生成可独立打开的 timeline.html、activations.csv、trace_meta.json 和 trace-check.json。[时间轴生成器和读图指南](../rtos_trace/README.md)介绍了按钮及后台线程。时间轴保留全程，统计可按窗口截取。可直接分析[查看器](../rtos_trace/index.html)导出的 CSV，此时不需要 Node.js，也无法重建完整时间轴。CSV 缺少全局缺口、创建和结束标记，应先从源文件核对。时间窗以首个内核事件为零点，单位为秒。完整激活须在窗口内，全文件不完整数单列。跨已知缺口、跨不完整激活的间隔不参与统计。生命周期按全文件统计，时延和周期按窗口统计，分位数采用最近秩，最差位置是激活 CSV 行号，含表头。

下游就绪事件落在上游首次切入至结束之间，仅表示候选关联。通知可合并，启动初次阻塞、缺失设备和同优先级切换要另行判断。分段运行含主动让出，运行片段含期间中断。通过同工况串口诊断计数增量对比两版，普通版没有 trace_drops。不能据此推断具体 ISR 耗时或实测 PWM 波形。

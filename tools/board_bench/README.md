# CoFly 三板实测记录器

用于[三机台架大纲](../../docs/three-board-bench.md)的 P0 / T00。从仓库根目录运行，使用 Python 3.10+ 和 pyserial。下列端口为示例，必须先核对实物和实际端口。`probe` 只枚举设备。`capture` 只打开明确指定的端口。

```powershell
$python = "tools/ground_station/.venv/Scripts/python.exe"
& $python -B -X utf8 -m tools.board_bench probe --list
& $python -B -X utf8 -m tools.board_bench capture --help
```

## 单板辨认

先按大纲隔离动力。由操作者确认刚刷入的 `teensy41` 发布版、目标板和串口，释放地面站或其他监视器的串口占用。先单独确认 A，完成后再单独确认 B 和 C。

```powershell
& $python -B -X utf8 -m tools.board_bench capture --live --port A=COM7 --seconds 30 --firmware-source "操作者确认本次使用 teensy41 发布版"
```

- 仅在烧录记录明确对应同一文件时传 `--flashed-sha256`。`manifest.json` 另存本地 `.pio/build/teensy41/firmware.hex` 的哈希。`CAPS.version` 仅标识协议。
- 连接先按序查询 `CAPS`、`CONFIG`、`DATA`、`TIMES`。以后只查询 `TIMES`，默认 1 Hz，可用 `--times-hz 0` 关闭后续查询。其余依赖主动流。
- 期望 `count=3`，`config_valid=1`，A/B/C 对应 ID 1/2/3，只有 A 是主机。检查所有有效 `DATA` 的 `locked=1`。身份冲突、失锁、响应超时或状态不再更新时，受影响的链路停止查询并保留被动记录。发现异常可按 Ctrl+C 收尾。
- 仅在操作者主动要求一次完整刷新时添加 `--read-params`。首次握手和状态检查通过后每板最多读一次。A 同时有 USB 与 X6 时只走 USB。断线后重开同一端口，新会话重新核对身份，不再读参数。无写参数、解锁、标定、重启或烧录功能。
- `--prompt "保持锁定"` 会记一条提示。在交互终端输入以 `?` 开头的提示或直接输入实际观察的事件并回车，两者分开写入 `markers.csv`。时间是人工标记时刻。

## 多链路与实板原始记录

确认各板和线束后，可同时记录多路。USB 为 921600，X6 为 57600，均 8N1。相同角色重复绑定和一个端口多次绑定会被拒绝。每条链路有独立的串口读取线程、队列与解析线程。若设备被替换，重新确认映射再开始新一轮。

```powershell
& $python -B -X utf8 -m tools.board_bench capture --live --port A=COM7 --port B=COM8 --port C=COM9 --port A-X6=COM12 --seconds 60 --condition "三板与 A 数传"
& $python -B -X utf8 -m tools.board_bench import-rx --label A "实板记录.log"
```

每轮在 `build/board_bench/` 下新建目录。先读 `report.md` 和 `metrics.csv`，再按 `events.jsonl` 的行号、`raw` 文件名和从 0 起算的 `offset`、`length` 定位原始字节。`elapsed_ns` 按主机单调时钟记录，接收行取包含行尾 LF 的串口读取时刻。不同端口应按该字段比较，写入文件的行序不代表跨端口到达先后。中途断开后未完成的行不会跨会话拼接。出现 `OVERFLOW` 时按丢失字节数报告缺口。

地面站“记录全部接收”导入只复制 RX 字节，`offset` 对应源文件字节位置。保留板上 `ms` 与原始顺序，主机采集时间为空，无法推断发送时间或往返延迟。`manifest.json` 记录的是导入操作时间和本地工作区。对外分享时注意本地清单包含设备信息。

全程进度记录在 `build/board_bench/progress.md`。报告只判断记录能直接支持的观测项。固件烧录来源、已有备份、标定与 SD 内容仍需按现场证据单独登记。

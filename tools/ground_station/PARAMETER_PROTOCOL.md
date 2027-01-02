# USB 参数协议

下文的 ASCII 帧用于 USB 和旧版数传。X6 二进制 v2 的参数定义校验、快照读取与补包见 [X6 数传](../../docs/x6-radio.md)。

参数页位于 `parameter_view.py`，完整地面站入口为 `main.py`。USB Serial 与地面站 `GCS` 指令共用一条连接。完整存储、迁移和开发规则见 [统一参数与持久存储](../../docs/parameter-storage.md)。

参数数量由当前固件返回，协议和固件服务最多支持 512 项。表格显示类型、范围和存储位置；双击当前值编辑，Enter 提交、Esc 取消。只读状态和生效方式仍保留在协议元数据中。浮点值采用能恢复 float32 的普通十进制，不使用科学计数法；整数拒绝小数、指数形式及 int32 溢出。列标题支持排序。

参数通过验证后先修改 RAM（重启参数修改的是待启动设置），返回 `OK / PENDING`。每种介质最后一次实际变动后等待 2 秒合并保存；相同值不重置计时，改回原值也作为一次 RAM 变动，仍到期保存，不与已保存值比较。普通 SD 参数在锁定或解锁时均可修改并到期保存；EEPROM 参数修改和专用校准流程要求锁定；重启参数变动立即提示重启并禁止解锁。保存失败保留 RAM 值，每 2 秒重试，通过异步 `STORAGE` 通知结果。手动修改零偏立即使内存校准无效。USB 断开后继续保存；保存前断电可能丢失修改。地面站重启命令先强制保存，失败则拒绝重启。完整 IMU 校准整组更新 RAM 后共用两秒延迟保存；全部校准字段必须位于同一介质。命令超时表示接收结果未确认，需重新读取，不自动重发 SET。

## 请求与回复

请求为 ASCII 行，末尾 LF；请求 ID 为 uint32。日志中仅 `@COFLY` 前缀行按协议解析。

实飞地面站首次识别固件后自动发起一次 `PARAM READ`，恢复 SD 默认参数成功、保存遥控校准成功或传感器校准生效后也会刷新一次。只切换页面、重复识别固件和单项写入不会触发读表。进度按实际收到的不同参数数量统计，收到完整表并通过校验后才替换显示。

意外断线保留最近一次完整快照并标记过期，暂停编辑并重试原端口。恢复后，USB 已有完整表时自动读回，X6 仅在定义缓存验证通过时自动读回。否则可点击“刷新参数”主动读取。手动断开清空会话并取消重连。

飞控接收完整命令行（含换行符）后，即使 USB 断开，也会按原有格式、锁定状态和参数范围等规则处理已接收的命令。断开会丢弃未完成的半行，旧连接的回复不会发到新连接。若写入后没有收到确认，结果仍待核实。恢复后核对最新读回的数值，避免重复写入。此规则要求飞控保持供电和运行，未进入接收队列或因溢出损坏的字节无法恢复。

客户端应使用非零请求 ID。读取参数表期间可能收到 ID 为 0 的主动遥测、存储通知和独立请求 ID 的 PING 回复。按 ID 和类型分发，仅用本次 READ 的 BEGIN、VALUE、END 更新列表与进度计时。详见[地面站协议](README.md)。

```text
PARAM READ 1
PARAM SET 2 aircraft_id 2
PARAM SET 3 aircraft_id 1
PARAM RESET_SD 5 CONFIRM
PARAM HELP
```

回复中 `\t` 代表实际制表符：

```text
@COFLY\t1\tBEGIN\tCOFLY_PARAMS\t74\tSD_READY\tLOADED\t57\t17\t0\t27
@COFLY\t1\tVALUE\tKp_roll_angle\tfloat\t0.25\t0\t10\tAttitude\tRoll angle P\tSD\tIMMEDIATE\tEDITABLE
@COFLY\t1\tVALUE\taircraft_id\tint\t0\t0\t3\tAircraft\tIdentity\tEEPROM\tREBOOT\tEDITABLE
...其余参数...
@COFLY\t1\tEND\t74
@COFLY\t2\tOK\taircraft_id\tint\t2\tPENDING
@COFLY\t4\tOK\tKp_roll_angle\tfloat\t0.3\tPENDING
@COFLY\t0\tSTORAGE\tEEPROM\tSAVED
@COFLY\t0\tSTORAGE\tSD\tSAVED
@COFLY\t3\tERROR\tLOCK_REQUIRED\tLock aircraft before changing identity or calibration
@COFLY\t5\tRESET_SD\t122\tSAVED
```

`BEGIN` 的首字段为固定文件标识 `COFLY_PARAMS`，不包含板卡或宏配置名称；三个统计字段依次为所选 SD 文件的匹配项、未匹配项和跳过旧项。未匹配项可能来自 EEPROM 或默认值。最后一字段为固件参数名称上限（默认 27），电脑按此上限校验导出名称，不填充字段。SD 和 USB 回复不再携带代次。

`VALUE` 为名称、类型、当前/待启动值、最小值、最大值、分组、说明、`SD|EEPROM`、`IMMEDIATE|REBOOT`、`EDITABLE|READ_ONLY`。电脑端仍支持以前未携带后三项元数据的格式。

`OK` 依次携带名称、类型、当前值、`SAVED|PENDING|RAM_ONLY`。`PENDING` 表示已接受，相关介质等待合并保存；`SAVED` 表示相关介质没有待保存变动。关闭 `sd_param_save_enabled` 时，SD 参数的 `OK` 和 `BEGIN` 的来源状态使用 `RAM_ONLY`。范围、只读和锁定验证失败不修改内存。错误包含 `UNKNOWN_PARAMETER`、`RANGE`、`READ_ONLY`、`LOCK_REQUIRED`、`NO_SD`、`SAVE_FAILED` 等。异步通知使用请求 ID 0：`@COFLY\t0\tSTORAGE\tSD|EEPROM\tSAVED|FAILED`；其中 `SAVED` 才表示本次合并写入及校验成功，`FAILED` 表示保留待保存状态并在 2 秒后重试。`BEGIN` 的来源状态 `PENDING` 表示仍有待写入参数。

`GCS CONFIG` 返回当前生效的 `aircraft_id` 和 `config_valid`，以及构型数量/姿态。参数页的编号/数量是待启动值，飞行页显示当前生效身份。

## CH5～8 参数映射

新版 `CAPS` 返回 `rc_map=3`。飞机锁定后，按 CH5、CH6、CH7、CH8 顺序一次发送四组参数名、负端值、正端值，再按相同顺序发送四个档数。未分配使用 `OFF 0 0`。两端可以相等。选择新目标时地面站用当前本地参数值填入两端，档数为 0，不触发读参。浮点参数的“开关”仍发送档数 2。档数 0 保持参数原调节方式，2～65535 表示含端点的等间距档数。未分配和 0/1 开关必须用 0。新版命令的档数字段全部必填，避免与旧版带档数的三路命令混淆。地面站连接 `rc_map=1` 或 `rc_map=2` 固件时仍按旧版三路格式发送。

下例给 CH5 绑定飞行模式，CH6 绑定刹车，CH7 配成 −5、0、5 三档，CH8 未分配。保存时有效通道的当前位置与映射同时生效。

```text
GCS RC_MAP 42 flight_mode 1 0 brake_enabled 1 0 configurationAngle -5 5 OFF 0 0 0 0 3 0
```

成功响应为 `RC_MAP`。`status=SAVED` 表示完整 SD 快照已读回验证，`status=RAM_ONLY` 表示已关闭 SD 保存。`status=PENDING` 表示内存已生效、仍有 SD 改动等待保存，包含启动时无卡的情况。飞控沿用普通参数的 `STORAGE` 通知和 2 秒重试机制。拒绝请求时返回 `ERROR`，包括 `LOCK_REQUIRED`、`BUSY`、`CHANNEL`、`CONFLICT`、`NOT_TUNABLE`、`RANGE`、`NOT_READY` 和 `SAVE_FAILED`。地面站不重发未确认的映射命令。

`DATA` 在新版中用 `levels5`、`levels6`、`levels7`、`levels8` 返回各通道档数，并返回 `sd_param_save=0|1` 和 `tune5`、`tune6`、`tune7`、`tune8`。每项为 `OFF`、`INVALID` 或 `参数名,负端值,正端值,当前参数值,输入有效标志`。开关关闭时 `RESET_SD` 和 `RC_SAVE` 返回 `SD_DISABLED`。`mode` 仍上报实际生效的手动或增稳模式。

## 恢复 SD 默认参数

`GCS CAPS` 通过 `param_reset_sd=1` 声明支持。USB 与 X6 均可发送 `PARAM RESET_SD id CONFIRM`；`CONFIRM` 是必需的显式确认参数。地面站在发送前显示默认取消的风险提示，成功后自动读回参数供核对。该命令不拆成逐项 `SET`，不会自动重试。

飞控要求飞机锁定、SD 可用且没有 SD 文件会话或正在进行的传感器校准。候选快照将所有 `ParameterStorage::SD` 项（包括只读项）设为注册表 `defaultValue`，EEPROM 项保留当前值。默认值在固件注册表构造时从变量初始值捕获，不使用开机时混入 EEPROM 值的加载缓冲。校验通过后同步写入一份完整 SD 快照并读回验证；成功才应用 RAM，清除原有 SD 待保存状态，保留 EEPROM 的值及待保存状态。重启生效项仍遵循原有重启锁存规则；整组 IMU 字段若改为 SD 存储，也随整组恢复。

成功回复为 `@COFLY\tid\tRESET_SD\tcount\tSAVED`，`count` 是恢复的 SD 参数总数，示例中的 122 仅供说明。只有此回复表示 SD 写入及校验已成功；不返回 `PENDING`。拒绝或保存失败使用普通 `ERROR` 回复，代码包括 `SYNTAX`、`LOCK_REQUIRED`、`BUSY`、`NO_SD` 和 `SAVE_FAILED`；失败不应用候选 RAM 值。超时或断线表示结果未知，客户端应重新读取核对，不能推断板上未执行。原有 SD 主/备文件保护继续生效，备份可能保留恢复前的值。

## 文件与运行成本

SD 主文件 `params.cfg`、回退文件 `params_backup.cfg`、EEPROM 槽与电脑文件均使用同一 ASCII/LF 文本容器：

```text
COFLY_PARAMS AIRCRAFT_COUNT=3 AIRCRAFT_ID=2
COUNT=2
gain:float=0.25
pwm_rev:int=-1
CRC32=xxxxxxxx
```

记录为 `name:float=value` 或 `name:int=value`，末尾 LF，没有名称补零或持久化 NUL。float32 使用可原样恢复数值的最短普通十进制；第一行以空格分隔 `COFLY_PARAMS`、`AIRCRAFT_COUNT`、`AIRCRAFT_ID`，第二行为 `COUNT`；飞机总数来自编译配置，编号来自保存快照中的 `aircraft_id`（0 表示未配置）。飞机元数据只记录来源，导入时不会据此改变目标身份或编译数量；不带内部参数 ID、代次、板卡名称及额外完成标记。CRC 尾部 15 字节，覆盖之前全部文本。

名称上限默认 27，每条占用随名称和数值变化，不再有固定偏移。EEPROM 主备槽各 2048 字节，有效文本不超过 2047 字节；SD 文件缓冲 103168 字节，文件须小于该容量，全表最多 512 项。均主数据优先、失败回退备份；写入前备份旧主数据，从备份恢复则直接修复主数据。

电脑导入允许在其他检查通过后确认 CRC 不匹配；固件读取介质仍严格校验 CRC。旧 `COFLY_PARAMS_V8` 文本及此前飞机信息分三行的文本仍可读取，飞控自动迁移、电脑重新导出时生成新格式；V7 二进制和其他旧格式不读取。详见存储说明。

参数服务静态预留 512 项缓存，SD 文件缓冲由记录兼容长度自动推导；参数名默认上限 27，可在 `src/parameters/parameter_storage_config.h` 配置为 1～128，地面站兼容到 128 字符。控制运算直接读取 RAM 变量；USB 每轮最多接收 64 字节或发送一行。2 秒等待不阻塞主循环；到期保存、CRC、读回校验仍同步执行，会延长该控制周期。本版尚未真机验证最坏周期。

## 飞行日志停止告警

当本次启动的日志文件无法恢复时，飞控在可用链路发送请求编号为 0 的 `LOG_ERROR`，随后约每 5 秒重复一次，便于稍后连接的地面站收到。USB 使用 `@COFLY\t0\tLOG_ERROR\t1\t16\n`，末两项为飞机编号及日志编号。X6 v2 的类型为 20，载荷为小端 `uint8 aircraft_id` 和 `uint16 file_number`，不占用主动流 seq。地面站按飞机和文件编号去重，告警不影响参数请求的匹配。开机无卡、文件浏览暂停、参数保存失败均有各自的状态。

## USB SD 文件协议 V1

`GCS CAPS` 增加 `sd_files=USB_V1` 和 `sd_block=4096`（支持的最大分块字节数）。复用 `@COFLY` 行帧与请求 ID，SD 命令只接受第一 USB CDC，普通/双串口调试固件一致，X6 不支持。除 `CANCEL` 外，每条命令都在飞控检查 `isFlightLocked()` 和 SD 就绪状态。所有数据和 UTF-8 路径/名称采用十六进制编码，避免换行、空格和普通诊断输出破坏行帧。绝对路径最多 255 字节，拒绝 `.`、`..`、空路径分量和反斜杠。

| 命令 | 回复类型和字段（以实际制表符分隔） |
| --- | --- |
| `SD LIST id path_hex` | `SD_BEGIN`，打开目录并替换之前的文件/目录 |
| `SD NEXT id` | `SD_ENTRY name_hex size modified DIR\|FILE`；到末尾为 `SD_END` |
| `SD OPEN id path_hex` | `SD_OPEN size`，只读打开文件，固定大小快照，偏移与 CRC 归零 |
| `SD READ id offset [block_size]` | `SD_DATA offset data_hex crc32`；到固定大小末尾为 `SD_EOF size crc32`；分块省略时为 256，指定时允许 1–4096 |
| `SD KEEP id` | `SD_KEEP`，维持当前会话 |
| `SD CANCEL id` | `SD_CANCEL`，关闭句柄并恢复日志/延迟 SD 保存，重复取消安全 |

`modified` 为 SD 原有本地时间 `YYYY-MM-DDTHH:MM:SS`，无有效时间为 `-`；大小和偏移为 uint64 十进制。新地面站按能力声明请求最多 4096 字节；旧固件没有 `sd_block` 时仍发送原四字段 READ，使用 256 字节；旧地面站连接新固件也保持 256 字节。行帧及隐藏后台流量的缓冲上限同步增至 8320 字节，USB 文件会话期间每控制周期最多发送 2048 字节且不超过 USB 可写空间。块和整文件 CRC32 均采用 IEEE 多项式 `0xedb88320`、初始值 `0xffffffff`、末尾异或 `0xffffffff`，与 Python `zlib.crc32` 相同，在线为八位十六进制。READ 必须从偏移 0 顺序读取，EOF 的 CRC 覆盖完整文件，包括空文件 CRC 0。

电脑一次仅发一条请求；超时或块校验失败时，最多尝试三次相同 ID/内容。飞控缓存最近一次原始命令和回复，重复 NEXT 不推进目录、重复 READ 不累计两次 CRC；客户端忽略迟到旧 ID。空闲 15 秒、USB 断开或解锁都会释放会话。电脑窗口空闲每三秒发 KEEP。错误仍为 `ERROR code message`，包含 `LOCK_REQUIRED`、`NO_SD`、`PATH`、`OPEN_FAILED`、`SESSION_EXPIRED`、`OFFSET`、`FILE_CHANGED`、`READ_FAILED` 和 `NAME_TOO_LONG`。

文件服务不写 SD 文件；首次会话开始时刷新已打开的日志，然后暂停日志与普通 SD 参数延迟保存。RC_SAVE 在文件会话期间拒绝保存；有待写 SD 参数时重启请求也不会抢占会话进行保存。关闭会话后普通保存流程继续。电脑侧完整校验通过后才将临时文件改成最终名称。

## 构建与验证

在本目录执行 `./build.ps1`，生成 `dist/CoFlyGroundStation.exe`。已通过的自动测试使用本机 socket 模拟飞控，覆盖 V8 文本文件与 CRC、USB 参数导入和失败处理。按项目要求，测试脚本在验证后删除。[旧版板上记录](BOARD_TEST_REPORT.md) 不代表本版已完成真机验证。

## 遥控器整组校准保存

`CAPS` 增加 `radio_calibration=SUPPORTED`，`DATA` 增加 `radio_valid=0/1`（主通道近期有效接收，包含 SBUS 失控/丢帧检查）。九步采样在地面站完成，确认前不改动飞控参数。

命令：`GCS RC_SAVE id min1 max1 trim1 rev1 min2 max2 trim2 rev2 min3 max3 trim3 rev3 min4 max4 trim4 rev4`。严格要求 16 个数值，分别绑定 CH1–4 的 MIN/MAX/TRIM/REV，范围以注册表为准；每轴总行程至少 400 μs，中位与端点距离必须大于现有死区。保留 DZ 和辅助通道。地面站在每步采样时检查 `radio_valid`，确认保存后立即发送这 16 个值。飞控检查锁定状态，验证整组参数后同步写入 SD 快照，读回校验成功才更新 RAM。

成功：`@COFLY\tid\tRC_SAVE\tstatus=SAVED`，不使用普通逐项 SET 的 PENDING 状态。飞控在传感器校准期间返回 `BUSY`，飞机解锁时返回 `LOCK_REQUIRED`，参数验证或 SD 保存失败时返回 `SAVE_FAILED`。失败不应用新的遥控 RAM 参数。保存请求超时为 10 秒；超时不能推断板上保存失败，应重新读取核对。该操作同时持久化快照中已有的其他待保存 SD 参数。

## 飞控版本

GCS CAPS 在 USB、X6 和板载 HIL 的回复中提供 git_commit 字段。PlatformIO 在编译时读取 git rev-parse --verify HEAD。返回 40 位小写十六进制提交号，不附加分支、编译时间或工作区修改标记。无法获取时固件返回 unknown，地面站也兼容缺失该字段的旧版回复。

## 心跳变化通知

每机维护两个独立的 uint32 计数器。USB 在原 1 Hz 心跳中附加 `param_rev` 和 `cal_rev`。X6 固件通过 `CAPS` 中的 `rev_heartbeat=1` 声明支持，新地面站将 PING 标志字节的 bit 1 置位，bit 0 仍表示请求降速。启用后在原 8 字节心跳载荷末尾依次追加两个小端 uint32。未协商时仍发送 8 字节载荷。地面站兼容两种长度。

- `param_rev` 在运行中的参数值实际改变时递增，包括本机设置、遥控调参和收到的 CAN 参数写入。重复写相同值、拒绝写入、仅改变勾选状态都不会递增。地面站在当前操作结束后发起一次 `PARAM READ`。计数不含来源、参数编号或对端确认。
- `cal_rev` 在飞控发送心跳时比较传感器可用性、校准任务状态、校准有效标志、空速校零、转角零点及 GPS 连接与定位状态。校准页收到变化后请求一次 `GCS TIMES`。采样时间推进、报文累计数和位置变化本身不会触发刷新。两个心跳间出现又恢复的短暂变化可能不会被观察到。

首个带计数的心跳建立基准。地面站按是否相等判断变化，允许计数回绕，多个更新合并处理。断开重连会重新建立基准。三机 SIL 通过相同的心跳字段通知地面站，虚拟传感器不提供实体校准。

## 三机同步

三机实机固件在机号有效时通过 CAPS 声明 `param_sync=2`。USB 和 X6 均可在 A、B、C 任一节点上查询及修改。X6 v2 使用命令类型 42，沿用长度前缀参数和 RESPONSE 回包。

三机 SIL 导入电脑参数表后，本地端口也声明 `param_sync=2`。地面站将勾选操作交给本机 SIL 节点，节点在两个完整控制步之间通过虚拟 CAN 发送参数帧。每机独立校验和保存，接收方不转发。同步掩码按地面站实际读取的参数顺序返回。板载 HIL 和其他机数不启用该接口。

```text
GCS SYNC 61
GCS SYNC 62 Kp_pitch_angle 1
PARAM SET 63 Kp_pitch_angle 5
GCS SYNC 64 Kp_pitch_angle 0
```

省略参数名和标志时查询本机。标志 1 从未选变为勾选时立即广播本机当前值，回复附带 name、value。标志 0 只取消本机勾选。回复中的 limit=32 是本机列表容量，超限新增返回 SYNC_FULL。

allowed 和 checked 按未排序的 PARAM READ 顺序，每个十六进制字符存四项，最低位为该组第一项。names 是所有 ASCII 参数名和各自尾部零字节依次拼接的 CRC32。storage 只表示本机存储状态，RAM_ONLY 为仅内存，PENDING 为待写卡，SAVED 为无待保存项。飞控间不交换勾选状态，地面站不提供跨机确认。旧版共享列表协议与本版不兼容。

同步资格由存储介质决定。SD 项都能勾选，EEPROM 项不参与。复选框权限与 PARAM SET 的编辑权限分开。Radio 标定、PWM 和 RC tuning 均在范围内。RC tuning 的 16 项仍由 RC_MAP 编辑，接收机锁定时才接受这些字段的 CAN 写入。接收端重新解析绑定、检查冲突及范围，不把新绑定当成一次本地旋钮动作。每帧只同步一个字段，多个映射字段不构成跨机原子事务。普通参数文件不携带列表。

三机 SIL 兼容省略遥控映射的旧电脑文件。未记录的字段以未绑定的默认值 0 初始化，收到非零同步值时更新内存副本，开启保存时补入对应记录并重算 COUNT 和 CRC32。无线和 USB 的参数页按当前飞控的 allowed 掩码显示勾选框。桌面 SIL 不驱动物理接收机。

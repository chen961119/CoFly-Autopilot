# CUAV NEO V2 卫星定位（u-blox M8N）

实飞和调试固件默认启用。各机只读取自己的 GPS，无需磁力计。未接模块时不等待搜星，不改动飞行模式、姿态、控制、CAN 对时或飞控时钟。HIL/SIL 保持现有传感器输入与日志协议。

## 连接和检查

[CUAV NEO V2 标准版](https://doc.cuav.net/gnss/neo-series/neo-v2.html) 使用 M8N 接收机，定位数据走 `Serial7` 和 UBX 协议。`GCS CAPS` 中的 `gps_module=CUAV_NEO_V2` 是固件配置的模块型号，`gps=M8N` 是接收机系列。实际在线状态由 `GCS TIMES` 报告。将 [flight_config.h](../config/flight_config.h) 中的 `USE_GPS_M8N` 设为 0 可关闭 GPS 任务并释放 Serial7。

### 5GTR7 四线连接

断开电池、USB 和其他电源。下表针对插入 CUAV 飞控的绿色 10 位原厂插头，以已核实的 5V 端为起点数线位。它与 [CUAV V5+ 手册中 06 GPS & SAFETY](https://manual.cuav.net/controller/V5plus_manual.pdf#page=1) 的飞控端信号相对应。不要按颜色或模块内部焊盘编号推断插头朝向。改装前后均应核对通断、极性和短路情况。

| HAPS50-CAN 底板 5GTR7 | NEO V2 原厂线束，从 5V 端数 | 模块端信号 |
| --- | --- | --- |
| 1，5 V | 第 1 根 | 5V |
| 2，GND | 第 10 根，另一端 | GND |
| 3，TX7（D29） | 第 2 根 | GPS RX |
| 4，RX7（D28） | 第 3 根 | GPS TX |

供电用稳压 5 V（模块标称 4.7～5.2 V），串口为 3.3 V 逻辑。[Teensy 4.1 数字输入不耐受 5 V](https://www.pjrc.com/store/teensy41.html)。其余 6 根线分开绝缘。此接法仅提供定位，未接入罗盘、灯、蜂鸣器和安全按钮。CAN 版不能按此表改线。

原有 [Holybro 串口 M8N](https://docs.holybro.com/gps-and-rtk-system/m8n-m9n-m10-gps/standard-m10-m9n-m8n-gps/pinout) 仍兼容。按其飞控端标号，5GTR7 的 1、2、3、4 分别对应 Holybro 10 针的 1、10、2、3 或 6 针的 1、6、2、3。

### 通信检查

1. 保持动力和执行器断开、飞控锁定，使用普通版固件。把天线朝上放在室外开阔处。
2. 在地面站打开“飞机设置 → 校准”，选中“卫星定位”。进入页面时查询一次，点击“刷新状态”可再次查询。USB、X6 都支持。直接在 USB 终端发送 `GCS TIMES 1` 加换行也能读取状态。
3. 先检查 `gps_frames` 是否增加，再看定位质量。两次查询相隔 10 秒，5 Hz 时应增加约 50 帧。没有定位也可收到 NAV-PVT。持续等待数据时检查 GPS TX/RX 和供电；有数据但配置未确认时优先检查飞控 TX7 到 GPS RX 这根线。
4. `gps_online` 表示最近 1.2 s 有新历元。`gps_valid` 表示本次定位达到质量门槛。断流时地面站隐藏历史坐标。未接模块时 `gps_baud` 表示当前尝试的波特率。
5. `gps_cfg` 表示四条配置都收到 ACK。`gps_cfg_err`、`gps_uart`、`gps_ck`、`gps_order` 分别累计配置失败、UART 硬件或缓冲区错误、目标报文校验失败、重复或异常时间。波特率扫描时可能出现串口错误，连接后关注增量。

## 数据路径

- [GPS 任务](../tasks/gps_task.cpp) 与其他辅助传感器同为优先级 3。串口沿用 DMA 环、IDLE/进度中断和控制期间延迟通知。中断不解析字节。任务只在收到数据或配置、超时检查到期时运行。
- [配置流程](gps.cpp) 先探测 [M8N 出厂波特率 9600](https://content.u-blox.com/sites/default/files/NEO-M8-FW3_DataSheet_UBX-15031086.pdf#page=25)，无响应则继续扫描 38400、115200 等[候选速率](gps.h)。收到端口回复、NAV-PVT 或带校验的 NMEA 后，在识别出的波特率上配置 UART1、200 ms 测量周期、空中小于 2g 动态模型、3D 定位和每个历元一条 NAV-PVT。只发运行时配置，不写入 GPS Flash。NMEA 仅用于识别串口，不参与定位解算。
- [UBX 组帧](ubx.cpp) 参考 [PX4 GPSDrivers](https://github.com/PX4/PX4-GPSDrivers/blob/main/src/ubx.cpp) 和 [u-blox M8 接口手册](https://core-electronics.com.au/attachments/localcontent/u-blox8-M8_ReceiverDescrProtSpec__UBX-13003221__Public_36616f12e7f.pdf)。按长度和 CK_A、CK_B 校验后再读取同一历元的位置、速度、精度和 UTC。校验失败重新寻找同步字。坏串口事件清空半帧。
- [质量与滤波](gps_filter.cpp) 选用 [PX4 v1.16 GNSS 质量检查](https://docs.px4.io/v1.16/en/advanced_config/tuning_the_ecl_ekf) 中可从单帧获得的条件。要求定位有效、3D 或 GNSS 加航位推算、经纬度合法、至少 6 星、0 < PDOP < 2.5、水平精度估计 < 3 m、垂直 < 5 m、速度 < 0.5 m/s。无静止漂移检查、持续时间准入或 EKF 导航融合。精度估计不是实际误差保证。
- 原始经纬度保持整数精度。三轴速度复用一阶低通，时间常数 0.20 s。海拔先按相邻两次向下速度的均值积分预测，再以 1.0 s 时间常数向 GPS 海拔修正。两个时间常数都是 CoFly 的初始选择。无需气压计，未融合 IMU。采样步长取 GPS 周内毫秒差，支持跨周。失效期间保留上一次滤波结果，第一份恢复的合格数据直接初始化。

## 日志

实飞 SD 日志末尾追加 `gps.*`。Logger 每秒采集 50 次，GPS 目标更新率为 5 Hz。分析时先看 `gps.online` 和 `gps.valid`，再按 `gps.raw.towMs` 去重。未通过质量检查的原始记录可用于排查。

| 字段 | 含义 |
| --- | --- |
| `gps.receivedMs`、`gps.lastValidMs` | 飞控上电至本次新历元、最近一次合格定位的毫秒数 |
| `gps.raw.towMs` | GPS 周内毫秒数，跨周回零 |
| `gps.raw.utcDate`、`utcHms`、`nano` | UTC 日期 YYYYMMDD、时间 HHMMSS 和带符号纳秒修正，仅在 `utcValid` 为 1 时使用 |
| `gps.raw.latE7`、`lonE7` | 纬度、经度，除以 10⁷ 得度 |
| `gps.raw.hMsl`、`gps.hMsl` | 原始和滤波海拔，单位 m，参考平均海平面 |
| `gps.raw.velocity[0..2]`、`gps.velocity[0..2]` | 原始和滤波北、东、下速度，单位 m/s，爬升时第 3 项为负 |
| `gps.raw.groundSpeed`、`gps.groundSpeed` | 模块报告的地速及水平滤波速度的模，单位 m/s |
| `gps.raw.course`、`courseAcc` | 地面航迹角及精度估计，单位 rad。需同时检查 `gps.valid`、`courseValid`。不能作为静止机头朝向 |
| `gps.raw.fixType`、`fixOk`、`satellites` | 定位类型、接收机有效标志和参与解算的卫星数 |
| `gps.raw.hAcc`、`vAcc`、`sAcc`、`pdop` | 水平、垂直、速度精度估计及位置精度因子 |

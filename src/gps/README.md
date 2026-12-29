# M8N 卫星定位

实飞和调试固件默认启用。各机只读取自己的 GPS，无需磁力计。未接模块时不等待搜星，不改动飞行模式、姿态、控制、CAN 对时或飞控时钟。HIL/SIL 保持现有传感器输入与日志协议。

## 连接和检查

[flight_config.h](../config/flight_config.h) 中的 `USE_GPS_M8N` 设为 0 可关闭 GPS 任务并释放 Serial7。默认配置适用于支持 UBX 的串口版 M8N。接线前断电，核对实际模块的供电和信号电平。Teensy 的串口信号为 3.3 V。下表按 [Holybro 原厂线束](https://docs.holybro.com/gps-and-rtk-system/m8n-m9n-m10-gps/standard-m10-m9n-m8n-gps/pinout) 插入飞控的一端编号。

| HAPS50-CAN 底板 5GTR7 | M8N 10 针 | M8N 6 针 |
| --- | --- | --- |
| 1，5 V | 1 | 1 |
| 2，GND | 10 | 6 |
| 3，TX7（D29） | 2，GPS RX | 2，GPS RX |
| 4，RX7（D28） | 3，GPS TX | 3，GPS TX |

标准串口模块只接这四根线。配置要求双向通讯，SCL、SDA 和其他线分别绝缘悬空。DroneCAN 版接线和协议不同。

1. 保持动力和执行器断开、飞控锁定，使用普通版固件。把天线朝上放在室外开阔处。
2. 在地面站打开“飞机设置 → 校准”，选中“卫星定位”。页面按进入时刻查询一次，离开再进入即可刷新。USB、X6 都支持。直接在 USB 终端发送 `GCS TIMES 1` 加换行也能读取状态。
3. 先检查 `gps_frames` 是否增加，再看定位质量。两次查询相隔 10 秒，5 Hz 时应增加约 50 帧。没有定位也可收到 NAV-PVT。持续等待数据时检查 GPS TX/RX 和供电；有数据但配置未确认时优先检查飞控 TX7 到 GPS RX 这根线。
4. `gps_online` 表示最近 1.2 s 有新历元。`gps_valid` 表示本次定位达到质量门槛。断流时地面站隐藏历史坐标。未接模块时 `gps_baud` 表示当前尝试的波特率。
5. `gps_cfg` 表示四条配置都收到 ACK。`gps_cfg_err`、`gps_uart`、`gps_ck`、`gps_order` 分别累计配置失败、UART 硬件或缓冲区错误、目标报文校验失败、重复或异常时间。波特率扫描时可能出现串口错误，连接后关注增量。

## 数据路径

- [GPS 任务](../tasks/gps_task.cpp) 与其他辅助传感器同为优先级 3。串口沿用 DMA 环、IDLE/进度中断和控制期间延迟通知。中断不解析字节。任务只在收到数据或配置、超时检查到期时运行。
- [配置流程](gps.cpp) 从 38400 开始扫描，收到端口回复、NAV-PVT 或带校验的 NMEA 后，在识别出的波特率上配置 UART1、200 ms 测量周期、空中小于 2g 动态模型、3D 定位和每个历元一条 NAV-PVT。只发运行时配置，不写入 GPS Flash。NMEA 仅用于识别串口，不参与定位解算。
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

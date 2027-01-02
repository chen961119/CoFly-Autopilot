# CoFly Autopilot 固件指南

本文负责当前 Teensy 4.1 固件的配置、接线与运行操作。控制逻辑见 [控制架构](control-architecture.md)，首次身份设置和存储机制见 [参数与持久存储](parameter-storage.md)。

## 配置与构建

| 配置 | 当前入口与默认值 |
| --- | --- |
| 飞机身份 | EEPROM 参数 `aircraft_id`，0 未配置，1=A～7=G，重启生效 |
| 组合数量 | `src/config/aircraft_config.h` 中 `COFLY_AIRCRAFT_COUNT`，默认 3，支持 1/3/5/7 |
| 单机/多机 | 由 `COFLY_AIRCRAFT_COUNT` 决定。数量 1 为单机，身份设为 A |
| IMU 与接收机 | `src/config/flight_config.h` 默认启用 `USE_BMI088_SPI` 和 `USE_SBUS_RX` |
| 俯仰与积分 | 在 A 上设 `pitch_controller=0` 选 PID，设为 1 选 INDI。[从机自动跟随并保存](../src/links/README.md)，升级时先刷从机再刷主机。把[相应增益](control-architecture.md#各环积分增益)设为 0 可关闭该环积分 |
| 特定机型宏 | `expensive` 当前注释停用，硬件配置以 `flight_config.h` 为准 |

同一数量和硬件配置的 A～G 共用固件，逐机设置身份并重启。改变数量需重新构建；已有参数不会因数量改变自动换成另一套增益。控制模式与策略入口见 [控制架构](control-architecture.md#模式策略和状态)。

固件在 Teensy 4.1（Cortex-M7，600 MHz）上运行 FreeRTOS，沿用 Arduino 驱动。发布环境 `teensy41` 和调试环境 `teensy41_debug` 共用仓库内的 [freertos-teensy 源码](../lib/freertos-teensy)，版本为 `11.2.0-4`，对应 FreeRTOS Kernel 11.2.0 与 Teensy 板级移植第 4 版。[上游版本](https://github.com/tsandmann/freertos-teensy/tree/b1943409de50e0514469ae0fc69a6f9ae17f6118)

在仓库根目录执行：

```sh
pio run -e teensy41
pio run -e teensy41 -t upload
pio device monitor -e teensy41
```

固件位于 `.pio/build/teensy41/firmware.hex`，上传协议为 `teensy-gui`，监视器默认 921600 baud。清理编译产物可执行 `pio run -e teensy41 -t clean`。若删除整个 `.pio/`，PlatformIO 会按 [platformio.ini](../platformio.ini) 重新安装 ArduinoEigen 等外部库。板级平台、配套 Arduino core、工具链和外部库若缺少本机缓存，仍需联网下载。`.pio/`、本机 IDE 配置和打包产物不提交。

板上断点调试使用 `teensy41_debug` 和 VS Code 的“TeensyDebug：编译、上传并调试”。调试固件的 `Serial` 保留地面站，`SerialUSB1` 用于 GDB；断点暂停时地面站请求也暂停。克隆后先构建以生成本机配置，详见 [板上调试](../tools/teensy_debug/README.md)。

## USB / X6 地面站

[地面站软件](../tools/ground_station/README.md) 位于 `tools/ground_station/`，支持参数读取、就地编辑、SD 恢复、重启提示、传感器/遥控/飞行数据显示及串口助手。参数页双击当前值编辑，Enter 保存，Esc 取消。启动方式、协议和电脑端依赖统一在工具文档维护。

实飞 Radio 锁存接收机通道，Flight Mode Manager 结合模式和目标参数发布控制快照。Telemetry 收到完整命令帧时处理请求，USB 以 5 Hz 发布飞行数据、2 Hz 发布构型、1 Hz 发布链路统计。X6 的 DATA、CONFIG、LINK 正常分别为 10、10、5 Hz，读表或拥堵时分别为 2.5、2.5、1.25 Hz。两端心跳均为 1 Hz。USB 参数与地面站协议共用 `Serial`，3DR X6 通过 `Serial8` 独立收发二进制 v2 帧。两条链路各自维护解析和回复状态；自动连接优先 USB，规则见地面站工具文档，接线和模块配置见 [X6 数传接入](x6-radio.md)。立即生效参数接受后在 RAM 中使用，Parameters 按事件更新内存，Storage 对各介质分别进行 2 秒合并保存；身份重启生效。USB/X6 地面站支持锁定后的 BMI088、空速和 MT6701 零点校准，分周期采样并返回进度。

## 执行器映射与方向迁移

本机五路通道依次为左副翼、右副翼、升降舵、油门、方向舵。安装参数为 `pwm_channel1_rev/trim/mode`～`pwm_channel5_rev/trim/mode`，trim 是绝对 PWM，五路默认均为 1500 μs。各路 mode 默认为 0，参数保存到本机 SD 卡。五路均直接调用 `actuatorCommandToPwm`，输入范围由 mode 决定，调用方负责匹配：

```text
mode_i == 0: command_i ∈ [-1,1]
  u = rev_i * command_i
  PWM_i = trim_i + u * (u >= 0 ? max_i - trim_i : trim_i - min_i)
mode_i == 1: command_i ∈ [0,1]
  u = rev_i < 0 ? 1-command_i : command_i
  PWM_i = min_i + u * (max_i - min_i)
```

trim 不随 rev 反向。模式 0 的 -1/0/+1 对应 min/trim/max；模式 1 的 0/0.5/1 对应 min/两端中点/max，trim 仅决定上电、锁定及异常回退位置。反向时交换端点。每周期读取当前参数，不缓存行程。当前舵面控制输出为 -1～1，应使用 mode=0；油门基础输出为 0～1，应设置 `pwm_channel4_mode=1`，不能继续依赖默认 0。模式设置不自动改变控制器或混控的输出坐标。油门混控和机间传输保持 0～1 的比例尺度，差动叠加后可超出标准范围，最后在物理 PWM 层限幅。副翼和升降舵均以下偏为正，逻辑油门不是物理推力。

升降舵 `pwm_channel3_rev` 默认为 1。**同一安装从旧上偏正语义升级时，应把旧保存的 rev3 取反后保存，例如 -1 改为 1。若旧 trim 表示相对 1500 的偏置，则新绝对 trim=1500+旧 trim，例如 50 改为 1550、-500 改为 1000。** 固件不自动转换旧偏置参数文件，须更新文件或重新设置并保存参数。全链路节点须同步更新归一化尺度，即使命令帧长度未变也不能混用；PID、交联和混控系数需按新行程尺度重新检查。

通道 3 的模式 0 以 trim 为零舵角。所有机号的 min/trim/max 默认为 1000/1500/2000 μs，INDI 默认上偏 15°、下偏 20°。各机的实际标定可写入 SD 卡，切换机号时保留卡上的有效值。换算方法见[升降舵三点标定](indi-variable-naming.md#升降舵三点标定)。

## 执行器锁定与限幅

各机上电独立锁定，锁定状态不经机间链路传播。**按键功能已更改。旧版长按 SW3 切换锁定、短按 SW3 清零和长按 SW1 标定的操作已取消。** 首次使用请断开动力和执行器，在台架上核对按键方向与实际 PWM。

| 按键 | 短按 | 长按至少 0.65 秒 |
| --- | --- | --- |
| 左键 SW1（BTN4，HAPS50-CAN 用 D41，旧板用 D31） | 循环选择当前页的下一项 | 返回上一级，首页取消选择 |
| 右键 SW3（BTN3，D36） | 进入选中项或确认 | 不执行操作 |

**锁定与解锁**　从无选中项的首页短按两次左键，选中右上角锁定状态。右键打开确认框，默认“取消”。短按左键选“确认”，再短按右键执行。长按左键或 6 秒无操作取消。确认、取消或超时后光标保留在锁定栏。短按左键选中 CAN，长按左键清除选择。核对屏幕实际状态，“已解锁”持续反白。两键同时按下不执行操作。身份未配置、IMU 校准无效、校准或参数维护进行中、需要重启时禁止解锁。屏幕异常时不要盲操作。

**屏幕方向**　0.96 英寸 128×64 I²C 屏使用 Wire1 和地址 `0x3C`。初始化时使用 `A0` 和 `C0` 同时反转列和行的映射，开机图、菜单和 HIL 页面均朝向站在机头前方的操作者。开机手势使用原始 128×32 位图，每行显示两次以适配 64 行面板，不再单独旋转。显示缓冲区每个像素只有亮、灭两态，白光屏亮点呈白色。

**首页**　上栏左侧为机号与日志号（如 `A #027`），两者一起反白时按右键进入 SD 信息。上栏右侧为锁定状态。横线下方按两列三行排列六个设备。短按左键依次选择 SD、锁定状态、CAN、IMU、RC、AIR、GPS、GCS，再回到 SD。进入详情后上栏左侧显示设备名，锁定状态仍可见。左键只在当前设备内切换，最右侧细条标出位置。主页在锁定和解锁时均按可见状态变化刷新。

**状态与诊断**　首页用 `--` 表示未启用、没有连接或已无通信，用 `NO` 表示已检测到异常，`OK` 表示工作正常。按右键进入详情查看诊断。是否在线按最近的接收情况判断，不能直接辨别连线是否插好。锁定切换或校准请求失败时，结果页只显示 `NO`，上栏继续显示本机实际锁定状态。短按右键查看本次失败原因，再短按右键回到原选项。长按左键逐级返回。查看原因不会重新发起操作。上电身份配置、IMU 校准要求和待重启提示仍优先显示。

- CAN 在 A 机统计最近 1 秒内有有效状态的不同从机。收齐显示 `OK`，部分收到或只收到无效帧显示 `NO`，完全没有相关帧显示 `--`。详情列出有效与应收数量（如 `1/2` 或 `4/6`）和超时数量。从机只统计 A 发给自己的指令，其他从机广播不算。单机 CAN、从机 RC 显示 `--`。
- IMU 在陀螺仪和加速度计均无近期采样时显示 `--`，只有一路超时或标定无效时显示 `NO`。详情先显示滚转、俯仰、偏航角（度），再显示陀螺仪、加速度计和校准项。任一采样超过 250 ms 未更新时隐藏旧角度。
- RC 无输入或超时显示 `--`，新帧报告失效保护或数值无效显示 `NO`。AIR 最近 250 ms 没有收到传感器数据时显示 `--`，收到数据但压差无效、未校零或空速过期显示 `NO`。零空速可以正常。
- GPS 未启用、等待首帧或断流时显示 `--`。已收到定位报文但尚未定位或质量不达标时显示 `NO`，定位有效显示 `OK`。进入详情可区分 `RX WAIT`（等待首帧）和 `RX TIMEOUT`（数据中断）。定位有效时可查看参与解算的星数、经纬度、海拔、地速、定位类型、有效性、水平精度估计和 PDOP。定位无效时隐藏位置与速度，断流时也隐藏星数。

**校准**　仅限已锁定、传感器有数据时操作。与解锁使用相同的二次确认。选择 IMU → IMU CAL 后保持水平静止约 3 秒，仅联合校准陀螺仪与加速度计。若上电显示 `IMU CAL REQUIRED`，右键可进入校准选项。选择 AIR → ZERO 时保持无风、两端无压差约 2 秒。MT6701 归零从地面站发起。等待 Mixer 确认锁定输出后才开始采样。`CAL APPLIED` 表示已在内存生效，`PENDING` 表示待保存，`SAVED` 表示存储已确认，`RAM ONLY` 表示仅本次上电有效。

模式灯为低电平点亮。`HMI` 启动时先熄灭两灯，配置有效时显示初始模式，无需等待第一帧遥控输入。随后 `HMI` 每 2 ms 读取最近一次混控采用的模式，只在灯态变化时写引脚。屏幕关闭或初始化失败不影响模式灯。手动时只亮 LED2（D32），增稳时两灯均灭。标定进度以 OLED 为准。

| 情况 | 本机输出 |
| --- | --- |
| 上电/锁定 | 直接输出本机通道绝对 trim，不应用 rev、控制指令或解锁软件限幅 |
| 解锁且控制值有效 | 按本通道软件上下限限幅后输出 |
| 控制值 NaN/Inf | 回退到本通道锁定位置 |
| 驱动范围 | FlexPWM 独立限制为 1000～2000 μs |

[FlexPWM 驱动](../src/mixer/actuators/actuator_flexpwm.cpp)按 200 Hz 输出，每帧 5 ms。500 Hz 控制循环写入缓冲区，各计数器在整帧边界装载最新脉宽。上电先加载五路锁定配平，在低电平期间接通引脚。初始化超时时引脚保持低电平，固件通过 USB 报错并每秒重试。HIL 只回传虚拟执行器指令。

拆桨并断开动力后，先用逻辑分析仪检查引脚 2～6 的周期、首个完整脉冲及重新锁定时的配平值。逐路改变指令，确认左右副翼能独立调整，油门锁定值符合电调要求。接入前确认所有舵机和电调支持 200 Hz。

**默认油门 trim=1500、mode=0，锁定油门仍为 1500 μs。对于以 1000 μs 为停机输入、1000～2000 μs 为工作范围的普通单向 PWM 电调，可设置 `pwm_channel4_mode=1`、`pwm_channel4_trim=1000`、`pwm_servo4_min_us=1000`、`pwm_servo4_max_us=2000`、`pwm_channel4_rev=1`，保存并确认上电恢复。此时锁定输出 1000，解锁后最终油门命令 0/0.5/1 对应 1000/1500/2000 μs。实际启动还取决于电调协议与行程标定；首次上电、固件变更和身份切换均须拆桨核对实际输出。**

五路软件上下限为 `pwm_servo1_min_us/max_us`～`pwm_servo5_min_us/max_us`。五路均默认为 1000～2000 μs。锁定或解锁时均可修改，接受后立即生效，在最后变动满 2 秒后保存到本机 SD，解锁时也会保存；每路须在驱动范围内满足 min≤max，相等允许。模式 0 另须满足 min≤trim≤max；模式 1 的 trim 允许在解锁范围外，但仍须在驱动范围内。零行程逆变换不会除以零。完整参数规则和异常恢复见 [参数声明](parameter-storage.md#参数声明)。

锁定输出不受软件限幅影响。例如油门 mode=1、trim=1000、软件下限=1100：锁定输出 1000 μs，解锁后有效输出最低 1100 μs，重新锁定回到 1000 μs。日志中的 `ActuatorOutput[0..4]` 保存锁定/最终限幅后的软件写出值。

## 主要硬件接口

| 接口 | 用途 |
| --- | --- |
| CH1、CH2 / 引脚 2、3 | 左、右副翼，共用 FlexPWM4 子模块 2，分别使用 A、B 输出 |
| CH3、CH4、CH5 / 引脚 4、5、6 | 升降、油门、方向，分别使用 FlexPWM2 子模块 0、1、2 的 A 输出 |
| SPI CS 10、37 | BMI088 加速度计、陀螺仪 |
| `Wire1`，SDA=17、SCL=16 | OLED、MT6701 夹角 |
| `Wire2`，SDA=25、SCL=24 | CUAV MEAS/MS4525 空速计，底板6号口 |
| 内置 SD | `datalogNNN.csv`、参数主备文件 |

在 [serial_config.h](../src/config/serial_config.h) 开头按注释分别选择底板按键和 SBUS 接口。两组各启用一行，修改后重新编译并烧录。默认选用 HAPS50-CAN 和 5GTR1。

| 配置 | 硬件接口 | 用途 |
| --- | --- | --- |
| `USBSerial` | `Serial` | 地面站、参数与调试 |
| 机间通信 | CAN3（D31 TX、D30 RX） | HAPS50-CAN 底板 U17、U18，共用 CAN FD 总线 |
| `SbusSerial` | `Serial1`（默认）或 `Serial2` | 主机 SBUS，5GTR1 / D0 或原 H1 第 6 路 / D7 |
| `GpsSerial` | `Serial7` | [CUAV NEO V2（M8N）四线连接](../src/gps/README.md)，5GTR7，TX=D29、RX=D28，自动识别波特率，8N1 |
| `TelemetrySerial` | `Serial8` | 3DR X6 双向地面站，115200 / 8N1，无流控（TX=35、RX=34） |

同一编队按[机间接口](../src/links/README.md)连接 CAN 总线，单机不启动 CAN。6 号口现用于空速计 Wire2，不得同时启用 Serial6。

### USB 供电时接入 SBUS

HAPS50-CAN 和 HAPS50-3imuindi 均可使用 5GTR1（U10，GH 1.25 mm 4 芯）。从元件面看，Teensy 的 USB 口朝上时，5GTR1 在两排 5GTR 插座的左上角。按**板端针号**接线，插头正面和线尾视角互为镜像。

| 5GTR1 板端 | 接收机端 |
| --- | --- |
| 1 · +5 V | 电源正极，先确认接收机支持 5 V |
| 2 · GND | 负极 / 地 |
| 3 · TX1 | 不接，线端绝缘 |
| 4 · RX1（D0） | SBUS OUT，3.3 V 逻辑 |

先断电核对线序，接收机暂不接。只用 USB 给飞控供电，量 1 脚对 2 脚应约为 +5 V。两版底板的 5GTR1 电源均接 Teensy VIN，依赖 VUSB 与 VIN 之间的出厂连接。不要把它与 H1 中排的 8 V 电源网相连，也不要并接其他电源。D0 直连 Teensy，若接收机信号输出为 5 V，须先用保持信号极性的电平转换器降到 3.3 V。核对后断电插线。见 [PJRC 供电和输入电平说明](https://www.pjrc.com/store/teensy41.html) 和 [串口引脚表](https://www.pjrc.com/teensy/td_uart.html)。

实飞和调试固件只在主机上启用实体接收机。标准反相 SBUS 使用 100000 baud、8E2，硬件串口负责反相。USB 串口仍可同时用于调试。专用 `teensy41_hil` 固件使用仿真端注入的遥控通道，切换插座不会改变 HIL 的输入源。

### CUAV MEAS/MS4525 空速计接6号口

MS4525 的 7 位地址为 `0x28`。`Startup` 配置 SDA=25、SCL=24 和 100 kHz 的 `Wire2`。开机校零按运行时的 5 ms 间隔取样，收齐 400 份通过复读的新压力后更新零点，正常约需 2 秒。连续三次短读或 2.5 秒内未收齐就跳过校零，继续启动。已开始的 I²C 事务受驱动自身超时限制。[应用层校零实现](../src/air_sensor/airspeed_sensor.cpp)

[MS4525 驱动](../lib/MS4525/MS4525.cpp)每次采样连续读两帧各 4 字节。首帧状态必须为 0，复读允许状态 0 或 2。两帧均拒绝压力或温度全零、满码。两次 11 位温度码必须相同，14 位压力码之差不能超过 255。双读总耗时达到 20 ms 则拒收，只将通过检查的第一帧计入采样。温度和时限参考 [PX4 MS4525DO](https://github.com/PX4/PX4-Autopilot/blob/a3a84e606d9c86bb994675850eb6b46fceccbd38/src/drivers/differential_pressure/ms4525do/MS4525DO.cpp#L136-L205)。本机 100 kHz 总线上复读时可能已完成新转换，压力也可能跨字节边界，因此保留原有的复读状态与压力差检查。

启动时 MS4525 和 MT6701 各最多探测三次。空速计探测需要一帧完整、状态为 0 或 2 且压力和温度均未出现极限码的响应。通过后启动 `AirspeedSensor`。两个角度寄存器均读成功时启动 `Rotate`。未识别的设备本次上电不再探测，也不能发起校准。接好后重新上电。未识别空速计时基础油门跟随遥控杆。

`AirspeedSensor` 每 5 ms 采集一次。主机对扣除零点后的带符号差压低通，每 20 ms 将窗口内有效结果的均值换算为空速并唤醒 `AirspeedBasedControl`。`airspeed_lpf_hz=0` 时直接换算最新有效差压。驱动拒收的读数不参与滤波。整窗缺样时，已在控速的回路沿用最近空速并暂停积分。超过 1 秒仍无新测量则直通。未校零、正在校零或反馈明确失效时不等待这个超时。详见[空速控制](airspeed-control.md)。

| 空速计标识 | 底板6号口 U6 针号 | 网络 / Teensy 引脚 |
| --- | --- | --- |
| 5V | 1 | +5V 稳压供电 |
| GND | 2 | GND |
| SCL | 3 | TX6 / 24 / SCL2 |
| SDA | 4 | RX6 / 25 / SDA2 |

空速计线序 `5V/SCL/SDA/GND` 与底板 `5V/GND/TX6/RX6` 不同，按信号转接，不能按顺序直接对插。模块5V供电与 I²C 信号电平不是同一要求；SCL/SDA 上拉须兼容 Teensy 的3.3V输入，若模块上拉到5V，使用 I²C 双向电平转换。外部上拉一般取 2.2～4.7 kΩ，接至3.3V，已有合适上拉时不要重复添加。上电校零时保持皮托管无气流、两路压力相等。

空速计独占 Wire2，OLED 与 MT6701 共用 Wire1。

在地面站参数页将 Debug 组的 `usb_airspeed_debug` 设为 1，可通过 USB 以最高 10 Hz 查看 `[AIRSPEED]`。`airspeed` 为单次换算空速，`filtered` 为控制器反馈空速，`dp` 为带符号差压。应同时核对零点、读数有效性和[异常计数](../src/parameters/README.md)。设为 0 关闭。该参数默认 0、立即生效，通过 SD 延迟保存。

引脚 9 与 6、引脚 33 与 4 分别共享 PWM 计数器，不能单独更改 PWM 频率。引脚 37 用作 BMI088 片选。参见 [Teensy 4.1 定时器分配](https://www.pjrc.com/teensy/td_pulse.html)。

## 传感器与统一测量接口

MT6701 位于 `Wire1` 的 7 位地址 `0x06`，先读 `0x03` 再读 `0x04`，14 位数据换算为 0～360°。`relativeAngle_ready` 减零点后转换到 ±180°，所有机号均只减去 offset，不再按左右机号反向；运行值以 rad 发布。地面站清零通过参数服务保存 `mt6701_zero`。读失败保留最后有效值，每 20 ms 重试，禁止保存错误零点。

地面站 `DATA.angle` 显示 MT6701 的 `relativeAngle_ready`（显示单位为度），有效性由本机 MT6701 读取结果决定。构型控制、分配、机间构型及地面站翼面图继续使用相邻 IMU 滚转差。完整构型显示需连接 A 主机。

在 [flight_config.h](../src/config/flight_config.h) 选择一个主 IMU。默认使用本机 BMI088。启用任一 I²C 选项时，默认 SPI 选项自动关闭。若同时指定多个驱动，编译会报错。

| 宏 | 采样方式 | 备注 |
| --- | --- | --- |
| `USE_BMI088_SPI` | 陀螺仪 2000 Hz，加速度计 1600 Hz | 每 2 ms 读取两路 FIFO 中已有的样本 |
| `USE_MPU6050_I2C` | 500 Hz，地址 `0x68` | 旧板选项，量程见 [mpu6050_config.h](../src/imu/mpu6050_config.h) |
| `USE_ICM42688P_I2C` | 500 Hz，地址 `0x69` | 使用前确认 U13 实装及安装方向 |

两种 I²C 配置每 2 ms 直接读取一组六轴数据。寄存器设置参考 [MPU-6050 寄存器手册](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf#page=12) 和 [ICM-42688-P 数据手册](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf#page=77)。切换型号后需要重新标定，并在台架上核对安装方向、反馈符号和任务时序。驱动初始化失败时保持锁定输出，每秒重试。HIL/SIL 的仿真输入独立于实飞驱动选择。

主程序通过 [imu_sampling.h](../src/imu/imu_sampling.h) 访问所选驱动。启动时，`initializeInitialAttitude()` 用首帧加速度初始化姿态。进入调度后，`imuSensorTask` 每 2 ms 调用 `Imu::readBatch()`，由 `Imu::filterBatch()` 逐样本更新滤波和姿态，有陀螺仪样本后才发布以下测量值。

| 接口 | 单位与顺序 |
| --- | --- |
| `ang_vel[3]`、`ang_vel_filtered[3]` | rad/s，X/Y/Z，分别为采集角速度和所有控制器共用的滤波反馈 |
| `ang_acc[3]` | rad/s²，X/Y/Z，由统一角速度反馈差分后低通得到 |
| `acc[3]` | g，X/Y/Z |
| `att[3]` | deg，滚转/俯仰/偏航 |
| `quat[4]` | W/X/Y/Z，沿用姿态算法约定 |

传感器层统一 X/Z 角速度符号。状态帧携带发送机的 `ang_vel_filtered[0]`，接收端直接用作对应飞机的滚转反馈。`ang_vel_B[3]`～`ang_vel_G[3]` 仅 `[0]` 有测量。

## 通信与日志

OLED 左上角机号旁显示日志状态。`#CHK` 表示等待首个有效控制周期或正在检查表头。固件写入 CSV 表头并同步，重新打开文件，核对长度并逐字节读回比对。通过后显示文件编号，如 `#027`。编号只代表本次启动的表头校验通过，后续数据行按原频率写入并定期刷新。右键进入 SD 详情，SIZE 为挂载时取得的卡总容量（MiB），不扫描剩余空间。

- GCS 最近 3 秒内没有有效 USB 或 X6 PING 或有效 USB 文件请求时显示 `--`。正在通信但发送阻塞时显示 `NO`。两路同时在线时，任一路正常即可显示 `OK`。
- `#PAU` 表示地面站正在浏览或下载 SD 文件，结束会话后恢复记录。
- 详情页 `ERR` 表示选取日志编号失败，或当前日志无法安全续写。此时本次启动停止记录。已取得编号的文件发生不可恢复错误时，USB 和 X6 均通知地面站，弹窗显示板号和文件名。

每次启动独占新建 `datalogNNN.csv`，创建失败用同一编号再试一次，不覆盖旧文件。表头首次失败时，仅在本次新建且尚未写入数据行的文件中重写表头并重新校验。数据行写入失败时，Storage 按原路径重新打开文件，核对写前偏移、前一行换行符和尾段长度。只移除本次短写的残行，重试一次原样本。如果整行已经落盘且逐字节一致，直接继续下一行。每两秒及打开文件会话、重启前的同步失败可单独重试一次，同步恢复后核对文件末尾，不重发整行。无法确认边界或重试失败时停止。诊断中的 `log_write_errors` 统计失败尝试，包含已恢复的故障。

SD 日志末尾记录 `commands.local.aileron1`、`commands.local.aileron2`、`commands.local.elevator`、`commands.local.throttle`、`commands.local.rudder` 五路本机逻辑指令。这些是本周期混控/融合后、PWM 映射前的归一化量，按原值保留六位小数；混控贡献可能超出标准范围。实际锁定/限幅后的 PWM 仍由 `ActuatorOutput[0..4]` 记录。

| 协议 | ID 或帧头 | 当前内容 |
| --- | --- | --- |
| 逐机指令 | 0x102～0x107 | 32 B，模式、五个控制量、俯仰目标、俯仰算法、阻尼标志、5 B 填充 |
| 状态广播 | 0x182～0x187 | 24 B，三轴姿态角和三轴角速度。三机追加滚转角加速度与耦合项，共 32 B |
| 地面站 | `GCS` / `PARAM` | USB / Serial8 ASCII 行协议 |

Serial8 旧 `AA 55` 气动读取和 `55 71` 二进制遥测已停用，避免吞掉地面站命令或混入文本回复；外部气动数据需另行分配串口。

实飞 SYNC（0x200）单独携带协议版本和同步序号。各机需要同步更新固件。详见[机间通讯模块](../src/links/README.md)。

各实飞节点的 `Logger` 以 50 Hz 采集状态，`Storage` 将快照写入 CSV。新版在 `airspeed` 之后直接记录 `relativeAngle_raw`，此处比旧版少五列。跨版本读取请按表头匹配列名。`wingAttitude[i][0]`、`wingAttitude[i][1]` 和 `wingRollRate[i]` 分别为滚转角、俯仰角（rad）和滚转角速度（rad/s）。索引 0～5 对应 B～G。先写六组姿态，再写六个角速度，最后记录左右链路时间。未接收的槽位初始为 0，停帧后保持最近的测量。浮点保留六位小数，枚举和布尔按整数记录。HIL 专有字段接在公共字段之后。

实飞有新输出时，本机 IMU 和邻机输入来自本次混控采用的控制快照。`dt` 表示相邻混控输出间隔。无新输出时，`dt` 为 0，表示保持命令并刷新当前测量。

遥控列 `radio_channel1_normalized`～`radio_channel8_normalized` 为 [-1,1]，油门最低值为 -1，控制目标 throttle 转为 0～1。SBUS 停帧时保留上次通道值，输入超时仅改变有效性。INDI 字段单位见 [INDI 变量约定](indi-variable-naming.md#变量与发布接口)。日志读取、FFT 与导出见 [飞行数据浏览器](../tools/flight_data_browser/README.md)。

## 开发与验收

应用任务的优先级、外设所有权和数据交接顺序见[系统架构](architecture.md#freertos-任务与数据流)。

发布固件通过 `usb_loop_rate_debug` 输出控制时序、日志计数与栈余量。上电首脉冲、参数恢复、后台负载、故障恢复及调试版启动交接的操作与判据见 [Teensy 4.1 FreeRTOS 真板测试单](teensy41-rtos-bench-test.md)。

`platformio.ini` 当前使用 `-w`、`-ffast-math`，相关验收要求及未闭环问题见 [软件需求](requirements.md)。

在仓库根目录运行以下主机回归。需要 Python 3 和能在本机运行的 C++17 编译器，默认命令为 `g++`，可用环境变量 `CXX` 指定路径。链路测试从本地 Git 历史读取 `3b38f89`，并使用 PlatformIO 已安装的 ArduinoEigen。

```sh
python tools/regression/flight_links/run.py
python tools/regression/flight_storage/run.py
python tools/regression/run_calibration.py
```

三个测试分别检查主从控制及线上帧的基线等价性、CSV 与 SD 事务，以及标定任务交接和时钟回绕。

修改控制逻辑后完成完整构建，硬件行为变更还需拆桨地面测试及相应飞行记录。历史数值报告及其产物已清理，不代表当前工作区已重新构建或完成板上验证。

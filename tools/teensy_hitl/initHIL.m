%% CoFly HITL，机数由 src/config/aircraft_config.h 的 COFLY_AIRCRAFT_COUNT 指定 · 先选择对象和指令源，再运行本脚本打开模型
% 首次使用、主宏变化或更新源码后，先在本目录运行 buildHIL。
% 无板闭环使用 sil，直接点击 Run。启动和停止时自动管理本机飞控实例。
clear hilCfg;
hilCfg.Plant = 'flexible';    % 柔性 3/5 机，或 'multibody' 多体 1/3/5/7 机

% [1] 指令源。script 打开脚本模型，rc_joystick 打开同对象的 _RC 模型。
% rc_test 独立打开 Test_RC_Joystick，不连接飞控。
hilCfg.ControlSource = 'script';
% hilCfg.ControlSource = 'rc_test';
% hilCfg.ControlSource = 'rc_joystick';


% [2] 网络目标端点：
%     'sil'      : 在本机运行主代码的 C++ 控制律，每机独立状态，机间串口使用内存队列。
%     'bench'    : 连接实物Teensy 4.1 飞控（PC=192.168.10.1, A 起依次 .10 至 .16）
%     'loopback' : 本机 Python 模拟板只返回预设 PWM，不运行飞控控制律，不能用于判断滚转收敛。
hilCfg.TargetEndpoint = 'bench';
hilCfg.AutoStartMock = true; % 仅 loopback 有效。外部自行启动模拟器时设为 false。

% [3] Inf 持续运行到手动停止。有限时长为 0.002 的整数倍，精简模式最长 600 s。
hilCfg.StopTime_s = Inf;
% hilCfg.StopTime_s = 24;

% [4] 脚本工况模式（仅 ControlSource = 'script' 时有效）：
%     'roll_step'  : 0~1s平飞，1~4s滚转+5°（StopTime<=5s则保持+5°），4~7s -5°，7s回正
%     'pitch_step' : 0~6 s 俯仰 3°/油门 0.30，6~15 s 俯仰 5°/油门 0.35，15~24 s 回到 3°/0.30
%     'yaw_step'   : 1s偏航+5°/s，4s -5°/s，7s回0
%     'hold'       : 全程平飞自稳保持（0°滚转 / 3°俯仰 / 0.30油门）
%     'extended'   : 26 s 复合滚转与俯仰测试机动
%     'custom'     : 使用下方 hilCfg.CustomScenario 自定义表
hilCfg.ScenarioMode = 'pitch_step';
hilCfg.TriggerMode = 'auto'; % 'manual' 在模型中双击 Trigger，ON 立即开始，OFF 回平并重新就绪
hilCfg.TriggerTime_s = [];   % auto 的仿真秒数。[] 沿用工况首个阶跃时刻，pitch_step 为 6 s
hilCfg.RadioRate_Hz = 100; % 模拟接收机帧率。两帧之间保持通道，不重复滤波。

% [5] 多体三机配平模板（其他机数复用同侧参数）与初始微扰：
%     'flat_cooperative'（默认平直协同）| 'natural_anhedral' | 'flat_outer'
hilCfg.TrimMode = 'flat_cooperative';
hilCfg.InitialRollPerturbation_deg = 2.0;   % 初始 2° 小滚转扰动，检查板端阻尼自稳

% [6] 仅三机多体支持 1，其余设 0。三机多体的外环制导接入开关（预留 L1 + TECS 轨迹跟踪）：
%     0 : 直接由脚本或遥控器控制（当前默认）
%     1 : 切换为模型内 Guidance_Command_Interface / L1_TECS_OuterLoop_Placeholder 输出
hilCfg.GuidanceMode = 0;

% [7] 真实时间限速开关（Simulink Real-Time Pacing）：
%     'auto' : 持续仿真、手动触发和遥控器手飞按 1.0x 节拍运行
%     'on'   : 按 1.0x 目标限速，实际墙钟耗时由本机负载决定
%     'off'  : 不限速，全速跑完
hilCfg.EnableRealTimePacing = 'auto';

% [8] 原始 UDP 报文全量抓包开关：
%     false : 【推荐默认】不缓存每轮收发原始字节，只保留每步 PWM/遥控/耗时/故障日志，Inf 只在内存保留最近 30～60 s，完整 Logger 持续写入电脑
%     true  : 记录每拍各轮全部原始 TX/RX 报文和分项耗时（仅调试协议时开启，最长支持 60 s）
hilCfg.RecordRawPackets = false;

% [9] 仿真结束后是否自动保存汇总结果到 COFLY_RUN 指定的目录，默认 runs/
hilCfg.AutoSaveLog = true;

% [10] 初始化完成后是否自动打开对应 .slx 模型窗口
hilCfg.OpenModel = true;

% [11] USB 实物遥控器映射参数（已按实测校准：单极性油门 [0.024, 0.968]、第5轴开关 [0, 1]、
%      CH1滚转<->轴4、CH4偏航<->轴1 互换、CH2俯仰反向）
%      若实测发现通道方向相反，调整对应的 AxisSign 后重跑 initHIL。飞行模式由主机 flight_mode 参数设定。
hilCfg.RC.AxisMap     = [4,  2,  3,     1,  5,  0,  0,  0];
hilCfg.RC.AxisSign    = [1, -1,  1,     1,  1,  1,  1,  1];
hilCfg.RC.AxisRawMin  = [-1, -1, 0.024, -1, 0, -1, -1, -1];
hilCfg.RC.AxisRawMax  = [ 1,  1, 0.968,  1, 1,  1,  1,  1];
hilCfg.RC.AxisTrim_us = [0,  0,  0,     0,  0,  0,  0,  0];
hilCfg.RC.Deadzone    = 0.02;
hilCfg.RC.DefaultNorm = [0,  0, -0.4,   0, -1,  0,  0,  1];
hilCfg.RC.PwmRange_us = [1000, 1500, 2000];

% [12] 自定义脚本矩阵模板（仅 ScenarioMode = 'custom' 时有效）
% 列定义：[时刻_s, 等效滚转_deg, 俯仰_deg, 油门_0到1, 偏航角速度_deg_s]
hilCfg.CustomScenario = [ ...
    0.0,   0.0, 3.0, 0.30, 0.0; ...
    1.0,   5.0, 3.0, 0.30, 0.0; ...
    5.0,   0.0, 3.0, 0.30, 0.0  ...
];

% [13] 虚拟参数导入（sil 和 bench 可用，实物板需支持参数导入的 HIL 固件）
% false  sil 使用主代码默认参数。bench 正常加载 SD，无有效 SD 参数时使用板载默认值。
% true   initHIL 时加载已校验的电脑参数表，Run 不再读文件。运行期间通过地面站的本地连接调参。
%        sd_param_save_enabled 为 1 时保存到电脑的对应参数表，为 0 时只在本次运行生效。
% 例如 flexible 三机使用 plants/flexible/params/{A,B,C}/params.cfg。
hilCfg.VirtualParamImport = true;

%% ======================== 2. 执行初始化 ==========================
rtPkgRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(rtPkgRoot, 'host','initialization'), '-begin');

[hilVars, hilModelName, hilScenarioSpec] = coflyRtInitWorkspace(hilCfg);

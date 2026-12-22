%% CoFly HITL，机数由 src/config/aircraft_config.h 的 COFLY_AIRCRAFT_COUNT 指定 · 先选择对象和指令源，再运行本脚本打开模型
% 首次使用、主宏变化或更新源码后，先在本目录运行 buildHIL。
% 无板闭环使用 sil，直接点击 Run。启动和停止时自动管理本机飞控实例。
clear hilCfg;
hilCfg.Plant = 'flexible';    % 柔性 3/5 机，或 'multibody' 多体 1/3/4/5/7 机
hilCfg.FlexibleThrustSlope = .01; % Flexible 配平点附近的仿真假设，单位 N/μs

% [1] 指令源。script 打开脚本模型，rc_joystick 打开同对象的 _RC 模型。
% rc_test 独立打开 Test_RC_Joystick，不连接飞控。
hilCfg.ControlSource = 'script';
% hilCfg.ControlSource = 'rc_test';
% hilCfg.ControlSource = 'rc_joystick';


% [2] 网络目标端点：
%     'sil'      : 在本机运行主代码的 C++ 控制律，每机独立状态，机间串口使用内存队列。
%     'bench'    : 连接实物Teensy 4.1 飞控（PC=192.168.10.1, A 起依次 .10 至 .16）
%     'loopback' : 本机 Python 模拟板只返回预设 PWM，不运行飞控控制律，不能用于判断滚转收敛。
hilCfg.TargetEndpoint = 'sil';
hilCfg.AutoStartMock = true; % 仅 loopback 有效。外部自行启动模拟器时设为 false。

% [3] 逻辑仿真时长（秒）：0.002 的整数倍；精简模式最大 600 s，开启原始报文抓包时最大 60 s
hilCfg.StopTime_s = 24.0;
% hilCfg.StopTime_s = 120.0;


% [4] 脚本工况模式（仅 ControlSource = 'script' 时有效）：
%     'roll_step'  : 0~1s平飞，1~4s滚转+5°（StopTime<=5s则保持+5°），4~7s -5°，7s回正
%     'pitch_step' : 0~6 s 俯仰 3°/油门 0.30，6~15 s 俯仰 5°/油门 0.35，15~24 s 回到 3°/0.30
%     'yaw_step'   : 1s偏航+5°/s，4s -5°/s，7s回0
%     'hold'       : 全程平飞自稳保持（0°滚转 / 3°俯仰 / 0.30油门）
%     'extended'   : 26 s 复合滚转与俯仰测试机动
%     'custom'     : 使用下方 hilCfg.CustomScenario 自定义表
hilCfg.ScenarioMode = 'pitch_step';

% [5] 多体三机配平模板（其他机数复用同侧参数）与初始微扰：
%     'flat_cooperative'（默认平直协同）| 'natural_anhedral' | 'flat_outer'
hilCfg.TrimMode = 'flat_cooperative';
hilCfg.InitialRollPerturbation_deg = 2.0;   % 初始 2° 小滚转扰动，检查板端阻尼自稳

% [6] 仅三机多体支持 1，其余设 0。三机多体的外环制导接入开关（预留 L1 + TECS 轨迹跟踪）：
%     0 : 直接由脚本或遥控器控制（当前默认）
%     1 : 切换为模型内 Guidance_Command_Interface / L1_TECS_OuterLoop_Placeholder 输出
hilCfg.GuidanceMode = 0;

% [7] 真实时间限速开关（Simulink Real-Time Pacing）：
%     'auto' : 遥控器手飞模式自动开启 1.0x 节拍限制；脚本模式默认关闭限速
%     'on'   : 按 1.0x 目标限速，实际墙钟耗时由本机负载决定
%     'off'  : 不限速，全速跑完
hilCfg.EnableRealTimePacing = 'auto';

% [8] 原始 UDP 报文全量抓包开关：
%     false : 【推荐默认】不缓存每轮收发原始字节，只保留每步 PWM/遥控/耗时/故障日志，支持最长 600 s
%     true  : 记录每拍各轮全部原始 TX/RX 报文和分项耗时（仅调试协议时开启，最长支持 60 s）
hilCfg.RecordRawPackets = false;

% [9] 仿真结束后是否自动保存汇总结果到 COFLY_RUN 指定的目录，默认 runs/
hilCfg.AutoSaveLog = true;

% [10] 初始化完成后是否自动打开对应 .slx 模型窗口
hilCfg.OpenModel = true;

% [11] USB 实物遥控器映射参数（已按实测校准：单极性油门 [0.024, 0.968]、第5轴开关 [0, 1]、
%      CH1滚转<->轴4、CH4偏航<->轴1 互换、CH2俯仰反向）
%      若实测发现任一通道方向相反（如 CH5 开关或 CH1/CH4），只需把对应 AxisSign 改为 -1 并重跑 initHIL 即可。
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
% true   自动读取 plants/<Plant>/params 下各机的参数表，每次 Run 通过 UDP 分发给对应飞控。
%       只覆盖本次会话的 RAM，结束后恢复，不写 SD 参数表或 EEPROM。
% 例如 flexible 三机使用 plants/flexible/params/{A,B,C}/params.cfg。
hilCfg.VirtualParamImport = true;

%% ======================== 2. 执行初始化 ==========================
rtPkgRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(rtPkgRoot, 'host','initialization'), '-begin');

[hilVars, hilModelName, hilScenarioSpec] = coflyRtInitWorkspace(hilCfg);

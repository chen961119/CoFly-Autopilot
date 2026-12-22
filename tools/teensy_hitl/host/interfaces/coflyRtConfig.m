function cfg = coflyRtConfig(plant)
%COFLYRTCONFIG 定义 CoFly 实时多机 HIL 的默认网络端点与遥控器校准参数。
%
% 说明：
%   1) Bench    : 实物Teensy 4.1 飞控台架网络（固定千兆交换机静态 IP）
%   2) Loopback : 本机 Python 模拟板端回环测试网络（127.0.0.x）
%   3) RC       : USB 实物遥控器（Pilot Joystick All）默认映射与微调参数

if nargin<1,plant='multibody';end
cfg.Count=coflyAircraftCount(plant);
%% 1. 实物台架网络端点（与板端网络配置一致）
cfg.Bench = struct();
cfg.Bench.PC        = '192.168.10.1';
cfg.Bench.PwmPort   = 14550;
cfg.Bench.BoardPort = 14551;
cfg.Bench.Boards    = arrayfun(@(k)sprintf('192.168.10.%d',9+k),1:cfg.Count,'UniformOutput',false);
cfg.Bench.FilterIP  = '0.0.0.0';

%% 2. 本机模拟板端回环网络端点（无实物验收测试专用）
cfg.Loopback = struct();
cfg.Loopback.PC        = '127.0.0.1';
cfg.Loopback.PwmPort   = 24550;
cfg.Loopback.BoardPort = 24551;
cfg.Loopback.Boards    = arrayfun(@(k)sprintf('127.0.0.%d',1+k),1:cfg.Count,'UniformOutput',false);
cfg.Loopback.FilterIP  = '0.0.0.0';

%% 3. USB 实物遥控器默认校准参数（可先用 ControlSource = 'rc_test' 实测调整）
% 8 通道协议约定：
%   CH1 = 组合体等效滚转 [-1, 1] -> ±80 deg
%   CH2 = 俯仰目标       [-1, 1] -> 3 deg ± 60 deg
%   CH3 = 油门指令       [-1, 1] -> [0, 1]
%   CH4 = 偏航角速率     [-1, 1] -> ±40 deg/s
%   CH5 = 飞行模式       (<= 0 为姿态增稳，> 0 为纯手动直通)
%   CH6 = 混控保留       (默认 -1)
%   CH7 = 构型切换       (0 为平展，±1 为 ±10 deg 构型)
%   CH8 = 刹车/急停保留  (默认 +1)
cfg.RC = struct();
cfg.RC.AxisMap     = [4, 2, 3, 1, 5, 0, 0, 0];
cfg.RC.AxisSign    = [1, -1, 1, 1, 1, 1, 1, 1];
cfg.RC.AxisRawMin  = [-1, -1, 0.024, -1, 0, -1, -1, -1];
cfg.RC.AxisRawMax  = [ 1,  1, 0.968,  1, 1,  1,  1,  1];
cfg.RC.AxisTrim_us = [0, 0, 0, 0, 0, 0, 0, 0];
cfg.RC.Deadzone    = 0.02;
cfg.RC.DefaultNorm = [0, 0, -0.4, 0, -1, 0, 0, 1];
cfg.RC.PwmRange_us = [1000, 1500, 2000];

%% 4. 实时 HIL 固定逻辑步长与帧率限幅
cfg.HilStep_s      = 0.002;
cfg.OfflineStep_s  = 0.005;
cfg.MaxStepsCompact = 300000;
cfg.MaxStepsRaw     = 30000;

end

function [scenarioWs, scenarioSpec] = coflyRtBuildRadioScenario(modeName, stopTime_s, customMatrix, params)
%COFLYRTBUILDRADIOSCENARIO 生成实时版 Simulink FromWorkspace 所需的 8 路脚本遥控指令序列。
%
% 输入参数：
%   modeName     - 工况名称：
%                  'roll_step'  : 0~1 s 平飞，1~4 s 等效滚转 +5°，4~7 s -5°，之后回正
%                  'pitch_step' : 默认 24 s，0~6 s 俯仰 3°/油门 0.30，6~15 s 俯仰 5°/油门 0.35，之后回到 3°/0.30
%                  'yaw_step'   : 0~1 s 0°/s，1~4 s +5°/s，4~7 s -5°/s，之后回 0
%                  'hold'       : 全程固定自稳名义指令（滚转 0°、俯仰 3°、油门 0.30、偏航 0）
%                  'extended'   : 26 s 复合滚转与俯仰测试机动（与 Aircraft261118_1802 一致）
%                  'custom'     : 由 customMatrix 提供 [时刻s, 滚转deg, 俯仰deg, 油门0~1, 偏航deg/s]
%   stopTime_s   - 仿真结束时间（s），必须为 0.002 的整数倍
%   customMatrix - 仅当 modeName='custom' 时使用的 N×5 数值矩阵
%
% 输出参数：
%   scenarioWs   - Simulink FromWorkspace 标准结构体（time, signals.values [M×8], signals.dimensions = 8）
%   scenarioSpec - 便于打印与记录的中文描述及分段数值表

if nargin < 3
    customMatrix = [];
end

if nargin<4 || ~isfield(params,'A')
    p=struct('maxRoll',80,'maxPitch',60,'Trim_pitch_angle',3,'maxYawRate',40);
else
    p=params.A;
end

modeKey = lower(strtrim(char(modeName)));
dt = 0.002;
validateattributes(stopTime_s, {'double'}, {'real', 'finite', 'scalar', 'positive'});
nSteps = round(stopTime_s / dt);
assert(abs(stopTime_s / dt - nSteps) < 1e-9, ...
    'CoFlyRT:InvalidStopTime', 'StopTime_s 必须是 0.002 s 的整数倍。');

% 默认 5 列表格式：[t_s, roll_deg, pitch_deg, throttle_01, yawRate_dps]
switch modeKey
    case 'roll_step'
        assert(stopTime_s > 1.0, ...
            'CoFlyRT:ShortStopTime', 'roll_step 在 t=1.0 s 发生阶跃，StopTime_s 必须大于 1.0 s。');
        if stopTime_s <= 5.0
            table = [ ...
                0.0,  0.0, 3.0, 0.30, 0.0; ...
                1.0,  5.0, 3.0, 0.30, 0.0; ...
                stopTime_s, 5.0, 3.0, 0.30, 0.0 ...
            ];
            desc = 't=1.0 s 起等效滚转 0° -> +5° 阶跃（保持至结束）';
        else
            table = [ ...
                0.0,  0.0, 3.0, 0.30, 0.0; ...
                1.0,  5.0, 3.0, 0.30, 0.0; ...
                4.0, -5.0, 3.0, 0.30, 0.0; ...
                7.0,  0.0, 3.0, 0.30, 0.0; ...
                stopTime_s, 0.0, 3.0, 0.30, 0.0 ...
            ];
            desc = 't=1 s +5° / t=4 s -5° / t=7 s 回正的滚转阶跃响应';
        end

    case 'pitch_step'
        assert(stopTime_s > 6.0, ...
            'CoFlyRT:ShortStopTime', 'pitch_step 在第 6 秒抬头，StopTime_s 必须大于 6 秒。完整试验用 24 秒。');
        table = [ ...
            0.0, 0.0, 3.0, 0.30, 0.0; ...
            6.0, 0.0, 5.0, 0.35, 0.0 ...
        ];
        desc = '第 6 秒抬头至 5°，油门指令 0.35';
        if stopTime_s >= 15.0
            table(end+1,:) = [15.0, 0.0, 3.0, 0.30, 0.0];
            desc = [desc '，第 15 秒回到 3°，油门指令 0.30'];
        end
        if stopTime_s > table(end,1)
            table(end+1,:) = [stopTime_s, table(end,2:end)];
        end

    case 'yaw_step'
        assert(stopTime_s > 1.0, ...
            'CoFlyRT:ShortStopTime', 'yaw_step 在 t=1.0 s 发生阶跃，StopTime_s 必须大于 1.0 s。');
        table = [ ...
            0.0, 0.0, 3.0, 0.30,  0.0; ...
            1.0, 0.0, 3.0, 0.30,  5.0; ...
            4.0, 0.0, 3.0, 0.30, -5.0; ...
            7.0, 0.0, 3.0, 0.30,  0.0; ...
            stopTime_s, 0.0, 3.0, 0.30, 0.0 ...
        ];
        desc = 't=1 s 偏航角速率 +5°/s，t=4 s -5°/s，t=7 s 回 0';

    case 'hold'
        table = [ ...
            0.0,        0.0, 3.0, 0.30, 0.0; ...
            stopTime_s, 0.0, 3.0, 0.30, 0.0 ...
        ];
        desc = '全程平飞自稳保持（滚转 0°、俯仰 3°、油门 0.30）';

    case 'extended'
        table = [ ...
            0.0,   0.0, 3.0, 0.30, 0.0; ...
            1.0,   5.0, 3.0, 0.30, 0.0; ...
            6.0,   0.0, 3.0, 0.30, 0.0; ...
            9.0,  -5.0, 3.0, 0.30, 0.0; ...
            14.0,  0.0, 3.0, 0.30, 0.0; ...
            17.0,  0.0, 5.0, 0.35, 0.0; ...
            21.0,  0.0, 3.0, 0.30, 0.0; ...
            max(stopTime_s, 26.0), 0.0, 3.0, 0.30, 0.0 ...
        ];
        desc = '26 s 复合滚转（±5°）与俯仰（5°）测试机动';

    case 'custom'
        validateattributes(customMatrix, {'double'}, {'real', 'finite', '2d', 'ncols', 5});
        assert(size(customMatrix, 1) >= 1 && customMatrix(1, 1) == 0, ...
            'CoFlyRT:InvalidCustomScenario', '自定义矩阵第一行时刻必须从 0 秒开始。');
        table = customMatrix;
        if table(end, 1) < stopTime_s
            lastRow = table(end, :);
            lastRow(1) = stopTime_s;
            table = [table; lastRow];
        end
        desc = '用户自定义分段脚本遥控指令';

    otherwise
        error('CoFlyRT:UnknownScenario', ...
            '未知 ScenarioMode "%s"，可选：roll_step | pitch_step | yaw_step | hold | extended | custom。', ...
            modeKey);
end

% 裁剪并对齐时间单调递减/越界点，保证零阶保持台阶无重时刻
table = table(table(:, 1) <= stopTime_s + 1e-9, :);
if isempty(table) || table(1, 1) > 0
    firstRow = [0.0, 0.0, 3.0, 0.30, 0.0];
    table = [firstRow; table];
end
[~, uniqueIdx] = unique(round(table(:, 1) / dt), 'stable');
table = table(uniqueIdx, :);

% 严格按照 CoFly 飞控归一化契约转换为 8 路 [-1, 1] 指令
nSeg = size(table, 1);
cmd8 = zeros(nSeg, 8);
cmd8(:, 1) = stick(table(:,2),p.maxRoll,'maxRoll');
cmd8(:, 2) = stick(table(:,3)-p.Trim_pitch_angle,p.maxPitch,'maxPitch');
cmd8(:, 3) = 2*table(:,4)-1;
cmd8(:, 4) = stick(table(:,5),p.maxYawRate,'maxYawRate');
% 当前仿真通过 flight_mode、configurationAngle 和 brake_enabled 参数配置控制行为。
cmd8(:, 5) = 0.0;
cmd8(:, 6) = -1.0;
cmd8(:, 7) = 0.0;
cmd8(:, 8) = 1.0;

% 饱和校验：确保不会发送超限指令触发协议中止
cmd8 = max(-1.0, min(1.0, cmd8));

% 构造阶梯时间序列供 FromWorkspace（Interpolate='off'）使用，确保 t=0 与阶跃点精确对齐 2 ms 节拍
timeVec = table(:, 1);
if numel(timeVec) == 1
    timeVec = [0.0; stopTime_s];
    cmd8 = [cmd8; cmd8];
end

scenarioWs = struct();
scenarioWs.time = timeVec;
scenarioWs.signals = struct();
scenarioWs.signals.values = cmd8;
scenarioWs.signals.dimensions = 8;

scenarioSpec = struct();
scenarioSpec.Mode = modeKey;
scenarioSpec.Description = desc;
scenarioSpec.Table = table;
scenarioSpec.Normalized8Ch = cmd8;

end

function value=stick(request,range,name)
if all(request==0),value=zeros(size(request));return;end
assert(isfinite(range) && range>0,'CoFlyRT:RadioRange','%s 无法反算非零指令。',name)
value=request/range;
if any(abs(value)>1)
    warning('CoFlyRT:RadioSaturation','场景超出 %s，已将杆量限制在满行程。',name)
end
end

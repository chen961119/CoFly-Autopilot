function [vars, modelName, scenarioSpec] = coflyRtInitWorkspace(cfg, prepareOnly)
%COFLYRTINITWORKSPACE CoFly 实时多机 HIL 初始化共用引擎。
%
% 说明：
%   完成以下工作（全程不主动发 UDP 报文，随后可在 Simulink 直接点绿色 Run）：
%     1. 校验 MATLAB、Windows x64 平台与本包 build/ 下的相关 MEX；
%     2. 添加本包搜索路径并检查是否有旧版同名模型处于打开状态；
%     3. 按对象准备多体配平变量或 Flexible 的构型和动力数据；
%     4. 配置目标网络端点（'bench' 实物、'sil' 本机飞控或 'loopback' 通信测试）；
%     5. 生成基础工作区控制变量 CL_RT_* 与遥控校准变量 CL_RC_*；
%     6. 将变量写入模型工作区与基础工作区，并可选自动打开对应 Simulink 模型。

% 仅供生成器在 SLX 尚不存在时准备编译环境。
if nargin < 2, prepareOnly=false; end
if nargin < 1 || isempty(cfg)
    cfg = struct();
end

%% 1. 补全默认配置与参数校验
pkgRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(pkgRoot, fullfile(pkgRoot, 'host','interfaces'), fullfile(pkgRoot, 'host','initialization'), '-begin');
if ~isfield(cfg,'Plant'),cfg.Plant='multibody';end
rtCfg = coflyRtConfig(strtrim(cfg.Plant));
n=rtCfg.Count;

defaults = struct( ...
    'Plant',                       'multibody', ...
    'ControlSource',               'script', ...
    'TargetEndpoint',              'loopback', ...
    'StopTime_s',                  10.0, ...
    'TriggerMode',                 'auto', ...
    'TriggerTime_s',               [], ...
    'RadioRate_Hz',                100, ...
    'ScenarioMode',                'roll_step', ...
    'TrimMode',                    'flat_cooperative', ...
    'InitialRollPerturbation_deg', 2.0, ...
    'GuidanceMode',                0, ...
    'EnableRealTimePacing',        'auto', ...
    'RecordRawPackets',            false, ...
    'AutoSaveLog',                 true, ...
    'AutoStartMock',               false, ...
    'SessionId',                   0, ...
    'TickCount',                   0, ...
    'OpenModel',                   false, ...
    'Verbose',                     true, ...
    'CustomScenario',              [], ...
    'VirtualParamImport',          false, ...
    'RC',                          rtCfg.RC ...
);

if isfield(cfg,'ScenarioMode') && strcmpi(strtrim(cfg.ScenarioMode),'pitch_step')
    defaults.StopTime_s = 24.0;
end
defaultNames = fieldnames(defaults);
for k = 1:numel(defaultNames)
    fn = defaultNames{k};
    if ~isfield(cfg, fn)
        cfg.(fn) = defaults.(fn);
    end
end

rcFields = fieldnames(rtCfg.RC);
for k = 1:numel(rcFields)
    rfn = rcFields{k};
    if ~isfield(cfg.RC, rfn)
        cfg.RC.(rfn) = rtCfg.RC.(rfn);
    end
end

plant=validatestring(lower(strtrim(char(cfg.Plant))),{'multibody','flexible'});
assert(strcmpi(strtrim(cfg.Plant),plant),'CoFlyRT:InvalidPlant','Plant 仅支持 multibody 或 flexible');
controlSource = lower(strtrim(char(cfg.ControlSource)));
assert(ismember(controlSource, {'script', 'rc_joystick', 'rc_test'}), ...
    'CoFlyRT:InvalidControlSource', ...
    'ControlSource 仅支持 ''script'' | ''rc_joystick'' | ''rc_test''。');

endpointMode = lower(strtrim(char(cfg.TargetEndpoint)));
assert(ismember(endpointMode, {'bench', 'sil', 'loopback'}), ...
    'CoFlyRT:InvalidEndpoint', ...
    'TargetEndpoint 仅支持 ''bench''、''sil'' 或 ''loopback''。');

validateattributes(cfg.StopTime_s, {'double'}, {'real','scalar','positive','nonnan'});
continuous=isinf(cfg.StopTime_s);
if continuous
    assert(~cfg.RecordRawPackets && cfg.TickCount==0,'CoFlyRT:Continuous','Inf 要求 RecordRawPackets=false 且 TickCount=0。')
end
manual=strcmp(validatestring(cfg.TriggerMode,{'auto','manual'}),'manual');
dt = rtCfg.HilStep_s;
assert(continuous || abs(cfg.StopTime_s / dt - round(cfg.StopTime_s / dt)) < 1e-9, ...
    'CoFlyRT:InvalidStopTime', 'StopTime_s 必须是 0.002 s 的整数倍。');

recordRaw = logical(cfg.RecordRawPackets);
maxAllowedS = rtCfg.MaxStepsCompact * dt;
if recordRaw
    maxAllowedS = rtCfg.MaxStepsRaw * dt;
end
assert(continuous || cfg.StopTime_s <= maxAllowedS + 1e-9, ...
    'CoFlyRT:StopTimeExceedsLimit', ...
    '当前 RecordRawPackets=%d 允许最长仿真 %.1f s；若需最长 %.1f s 请设 RecordRawPackets=false。', ...
    double(recordRaw), maxAllowedS, rtCfg.MaxStepsCompact * dt);

assert(ismember(cfg.GuidanceMode, [0, 1]), ...
    'CoFlyRT:InvalidGuidanceMode', 'GuidanceMode 仅支持 0（直通）或 1（L1+TECS 外环接口）。');

validateattributes(cfg.RC.AxisMap,     {'double'}, {'real', 'finite', 'integer', 'numel', 8, '>=', 0, '<=', 6});
validateattributes(cfg.RC.AxisSign,    {'double'}, {'real', 'finite', 'numel', 8});
assert(all(ismember(cfg.RC.AxisSign(:), [-1, 1])), ...
    'CoFlyRT:InvalidAxisSign', 'RC.AxisSign 仅允许取 +1 或 -1。');
validateattributes(cfg.RC.AxisRawMin,  {'double'}, {'real', 'finite', 'numel', 8});
validateattributes(cfg.RC.AxisRawMax,  {'double'}, {'real', 'finite', 'numel', 8});
for chIdx = 1:8
    if cfg.RC.AxisMap(chIdx) > 0
        assert(cfg.RC.AxisRawMax(chIdx) > cfg.RC.AxisRawMin(chIdx), ...
            'CoFlyRT:InvalidAxisRange', ...
            '已映射通道 CH%d 的 AxisRawMax (%g) 必须大于 AxisRawMin (%g)。', ...
            chIdx, cfg.RC.AxisRawMax(chIdx), cfg.RC.AxisRawMin(chIdx));
    end
end
validateattributes(cfg.RC.AxisTrim_us, {'double'}, {'real', 'finite', 'numel', 8, '>=', -400, '<=', 400});
validateattributes(cfg.RC.Deadzone,    {'double'}, {'real', 'finite', 'scalar', '>=', 0, '<=', 0.3});
validateattributes(cfg.RC.DefaultNorm, {'double'}, {'real', 'finite', 'numel', 8, '>=', -1, '<=', 1});
validateattributes(cfg.RC.PwmRange_us, {'double'}, {'real', 'finite', 'numel', 3, 'increasing'});

%% 2. 路径管理、缓存隔离与 MEX 校验
assert(strcmp(mexext, 'mexw64'), ...
    'CoFlyRT:Platform', '实时版预编译 MEX 仅适用于 Windows x64（mexw64）。');

cacheRoot = getenv('COFLY_RUN');
if isempty(cacheRoot), cacheRoot=fullfile(pkgRoot,'_work'); end
Simulink.fileGenControl('set', ...
    'CacheFolder',   fullfile(cacheRoot, 'cache'), ...
    'CodeGenFolder', fullfile(cacheRoot, 'codegen'), ...
    'createDir',     true);

buildDir = fullfile(pkgRoot, 'build');
plantDir = fullfile(pkgRoot, 'plants','multibody','plant');
assert(isfolder(buildDir),'CoFlyRT:BuildRequired','尚未构建主机模块，请先运行 buildHIL。')
if strcmp(endpointMode,'sil') && ~strcmp(controlSource,'rc_test')
    for board=1:n
        assert(isfile(fullfile(buildDir,'sil',sprintf('n%d',n),sprintf('node_%d.dll',board))),...
            'CoFlyRT:BuildRequired','缺少 %d 机 SIL 模块，请先运行 buildHIL。',n)
    end
end
addpath(plantDir, buildDir, fullfile(pkgRoot, 'host','interfaces'), fullfile(pkgRoot, 'host','initialization'), pkgRoot, '-begin');

flexible=strcmp(plant,'flexible') && ~strcmp(controlSource,'rc_test');
if strcmp(controlSource,'rc_test')
    requiredMex={};
elseif flexible
    assert(cfg.GuidanceMode==0,'CoFlyRT:FlexibleGuidance','flexible 仅支持脚本或遥控直通，请设置 GuidanceMode=0');
    requiredMex={'cofly_rt_lockstep_sfun','flexible_sfun','flexible_mex'};
else
    if n==3
        requiredMex={'cofly_rt_lockstep_sfun','multibody_sfun','multibody_mex'};
    else
        assert(cfg.GuidanceMode==0,'CoFlyRT:Guidance','非三机模型仅支持 GuidanceMode=0')
        requiredMex={'cofly_rt_lockstep_sfun','fleet_sfun'};
    end
end
if ~strcmp(controlSource,'rc_test'),requiredMex{end+1}='surface_sfun';end
if ~strcmp(controlSource,'rc_test') && ~flexible,requiredMex{end+1}='servo_sfun';end
for k = 1:numel(requiredMex)
    mName = requiredMex{k};
    expectedPath = fullfile(buildDir, [mName '.' mexext]);
    assert(isfile(expectedPath), ...
        'CoFlyRT:MissingMex', '请先运行 buildHIL，缺少本机 MEX 文件 %s', expectedPath);
    actualPath = which(mName);
    assert(strcmpi(actualPath, expectedPath), ...
        'CoFlyRT:MexPathConflict', ...
        'MEX "%s" 解析到了其他目录：%s\n期望路径：%s', mName, actualPath, expectedPath);
end

%% 3. 选择构建产物。运行期不生成模型、不编译。
[modelPath,modelName,modelsDir]=coflyModelPath(pkgRoot,plant,controlSource,n);
if ~prepareOnly
    stamp=fullfile(modelsDir,'built.mat');
    assert(isfile(stamp) && isfile(modelPath),'CoFlyRT:BuildRequired',...
        '缺少 %d 机 %s 的构建产物，请先运行 buildHIL。',n,plant)
    data=load(stamp,'info');
    assert(isfield(data.info,'liveStation') && isfield(data.info,'surfaceInput') && data.info.surfaceInput==3 && ...
        (~flexible || (isfield(data.info,'flexibleActuators') && data.info.flexibleActuators==1)) && ...
        data.info.count==n && strcmp(data.info.release,version('-release')) && ...
        ismember(modelName,data.info.models),'CoFlyRT:BuildRequired','执行机构接口、机数或 MATLAB 版本不匹配，请重新运行 buildHIL。')
    if bdIsLoaded(modelName)
        assert(strcmpi(get_param(modelName,'FileName'),modelPath),'CoFlyRT:ModelConflict',...
            '已有另一份同名模型，请先保存并关闭 %s。',modelName)
    end
end

%% 4. 组装遥控器变量、脚本场景变量与控制开关
vars = struct();
vars.CL_RT_Plant = plant;
vars.CL_RT_Count = n;
if flexible
    vars.CL_Flexible_Case=fullfile(pkgRoot,'plants','flexible','data',sprintf('case%d.bin',n));
    assert(isfile(vars.CL_Flexible_Case),'CoFlyRT:FlexibleCase','缺少对应构型 %s',vars.CL_Flexible_Case);
end
vars.CL_ControlSource      = controlSource;
vars.CL_RT_Step_s          = dt;
vars.CL_RT_StopTime        = double(cfg.StopTime_s);
vars.CL_RT_SessionId       = double(cfg.SessionId);
vars.CL_RT_TickCount       = double(cfg.TickCount);
vars.CL_RT_RecordRawPackets = double(recordRaw);
vars.CL_RT_GuidanceMode    = double(cfg.GuidanceMode);
vars.CL_RT_AutoSaveLog     = logical(cfg.AutoSaveLog);
vars.CL_RT_PkgRoot         = pkgRoot;
vars.CL_RT_EndpointMode    = endpointMode;
vars.CL_RT_FlightParams    = struct();
vars.CL_RT_VirtualFiles    = uint8([]);
vars.CL_RT_ParamDir        = '';
validateattributes(cfg.VirtualParamImport,{'logical'},{'scalar'})
if cfg.VirtualParamImport && ~strcmp(controlSource,'rc_test')
    assert(~strcmp(endpointMode,'loopback'),'CoFlyRT:VirtualEndpoint',...
        '虚拟参数导入需要 sil 或 bench。loopback 仅返回预设 PWM。')
    vars.CL_RT_ParamDir=fullfile(pkgRoot,'plants',plant,'params');
    [vars.CL_RT_FlightParams,vars.CL_RT_VirtualFiles]=coflyReadFlightParams(vars.CL_RT_ParamDir,n);
end

% 与 Test_RC_Joystick.slx 完全兼容的遥控器校准变量
vars.CL_RC_AxisMap     = reshape(double(cfg.RC.AxisMap), 8, 1);
vars.CL_RC_AxisSign    = reshape(double(cfg.RC.AxisSign), 8, 1);
vars.CL_RC_AxisRawMin  = reshape(double(cfg.RC.AxisRawMin), 8, 1);
vars.CL_RC_AxisRawMax  = reshape(double(cfg.RC.AxisRawMax), 8, 1);
vars.CL_RC_AxisTrimUs  = reshape(double(cfg.RC.AxisTrim_us), 8, 1);
vars.CL_RC_Deadzone    = double(cfg.RC.Deadzone);
vars.CL_RC_DefaultNorm = reshape(double(cfg.RC.DefaultNorm), 8, 1);
vars.CL_RC_PwmRangeUs  = reshape(double(cfg.RC.PwmRange_us), 3, 1);

mode=cfg.ScenarioMode;
if ~strcmp(controlSource,'script'),mode='hold';end
% 工况相对时间与仿真停止时间相互独立。只有 Run 的首个时刻使用自动触发绝对时间。
duration=26;
if strcmpi(mode,'custom') && ~isempty(cfg.CustomScenario)
    duration=max(duration,ceil(cfg.CustomScenario(end,1)));
elseif strcmpi(mode,'roll_step') && cfg.StopTime_s<=5 && ~manual
    duration=5;
end
[vars.CL_RT_RadioScenario,scenarioSpec]=coflyRtBuildRadioScenario(mode,duration,cfg.CustomScenario,vars.CL_RT_FlightParams);
radio=vars.CL_RT_RadioScenario;
vars.CL_RT_Sequence=[radio.time radio.signals.values];
vars.CL_RT_Receiver=coflyReceiverConfig(vars.CL_RT_FlightParams,cfg.RadioRate_Hz);
trigger=cfg.TriggerTime_s;
if isempty(trigger),trigger=radio.time(2);end
validateattributes(trigger,{'double'},{'scalar','finite','real','nonnegative'})
if manual, trigger=-1;end
vars.CL_RT_Trigger=trigger;
definitions=uint8([]);
if ~isempty(vars.CL_RT_ParamDir)
    descriptors=fullfile(buildDir,'sil',sprintf('n%d',n),'parameters.tsv');
    assert(isfile(descriptors),'CoFlyRT:BuildRequired','缺少仿真参数定义，请先运行 buildHIL。')
    definitions=uint8(fileread(descriptors));
end
vars.CL_RT_Live={double(strcmp(endpointMode,'sil')),'',definitions};

%% 5. 若非纯遥控器标定模式，执行三机配平并配置模型与 UDP 端点
plantVars=struct;
if ~flexible && ~strcmp(controlSource, 'rc_test')
    a = aircraft3HilPrepare(cfg.TrimMode, rtCfg.OfflineStep_s);
    a.x0(4) = a.x0(4) + deg2rad(double(cfg.InitialRollPerturbation_deg));
    plantVars = aircraft3_block_parameters(a, a.x0);
    plantFields = fieldnames(plantVars);
    for k = 1:numel(plantFields)
        fn = plantFields{k};
        vars.(fn) = plantVars.(fn);
    end
    vars.CL_TrimResult = a;
    if n~=3, vars.CL_Fleet=coflyFleetParameters(plantVars,n); end
end

if prepareOnly,return;end
% 将全部变量写入 Base Workspace
allFields = fieldnames(vars);
for k = 1:numel(allFields)
    assignin('base', allFields{k}, vars.(allFields{k}));
end

% 加载目标模型并更新模型工作区与参数
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end

if ~strcmp(controlSource, 'rc_test')
    mw = get_param(modelName, 'ModelWorkspace');
    plantFields = fieldnames(plantVars);
    for k = 1:numel(plantFields)
        fn = plantFields{k};
        mw.assignin(fn, plantVars.(fn));
    end

    % 按目标端点更新 UDP Receive 与 各板 UDP Send（仅值有变化时写入，尽量保持模型不脏）
    if strcmp(endpointMode, 'bench')
        net = rtCfg.Bench;
    else
        net = rtCfg.Loopback;
    end
    updateUdpEndpoints(modelName, net);
    % 每次初始化显式设置，避免上次临时参数在关闭开关后继续生效。
    codec=[modelName '/UDP_transaction_at_2ms/CoFly V2 encode and decode MEX'];
    args='CL_RT_SessionId, CL_RT_TickCount, CL_RT_Step_s, CL_RT_RecordRawPackets';
    args=sprintf('%s, %d, CL_RT_Count, CL_RT_VirtualFiles, CL_RT_Receiver, CL_RT_Live',args,flexible || n~=3);
    setIfDifferent(modelName,'InitFcn','coflyBeginRun;')
    if strcmp(controlSource,'script')
        if manual, label='手动 ON / OFF'; else, label=sprintf('自动  %g s',trigger);end
        setIfDifferent([modelName '/Trigger'],'AttributesFormatString',label)
        setIfDifferent([modelName '/Trigger'],'sw','0')
    end
    limit='inf';if continuous,limit='15000';end
    sinks=find_system(modelName,'BlockType','ToWorkspace');
    for k=1:numel(sinks),setIfDifferent(sinks{k},'MaxDataPoints',limit);end
    scopes=find_system(modelName,'BlockType','Scope');
    for k=1:numel(scopes)
        displayConfig=get_param(scopes{k},'ScopeConfiguration');
        displayConfig.DataLoggingLimitDataPoints=continuous;
        if continuous,displayConfig.DataLoggingMaxPoints='15000';end
    end
    setIfDifferent(codec,'Parameters',args)
    if strcmp(endpointMode,'sil') || (cfg.AutoStartMock && strcmp(endpointMode,'loopback'))
        setIfDifferent(modelName,'StartFcn','coflyLoopback(''start'',bdroot);')
        setIfDifferent(modelName,'StopFcn','coflyEndRun;coflyLoopback(''stop'',bdroot);coflyRtHilStopSummary(bdroot);')
    else
        setIfDifferent(modelName,'StartFcn','')
        setIfDifferent(modelName,'StopFcn','coflyEndRun;coflyRtHilStopSummary(bdroot);')
    end

    % 设置实时限速模式（EnablePacing）：手飞自动开启 1.0x 限速，脚本测试默认全速
    pacingMode = resolvePacingSetting(cfg.EnableRealTimePacing, controlSource);
    if (continuous || manual) && strcmpi(string(cfg.EnableRealTimePacing),"auto"),pacingMode='on';end
    setIfDifferent(modelName, 'EnablePacing', pacingMode);
    if strcmp(pacingMode, 'on')
        setIfDifferent(modelName, 'PacingRate', '1');
    end
    setIfDifferent(modelName, 'StopTime', 'CL_RT_StopTime');
    vars.CL_RT_EnablePacing = pacingMode;
    assignin('base', 'CL_RT_EnablePacing', pacingMode);
else
    vars.CL_RT_EnablePacing = 'on';
    assignin('base', 'CL_RT_EnablePacing', 'on');
end

if cfg.OpenModel
    open_system(modelName);
    % SLX 可能恢复到上次保存的子系统页。初始化后显示整个顶层。
    if strcmp(get_param(modelName,'Open'),'off')
        open_system(modelName,'force');
    end
end

%% 6. 打印清晰的初始化汇总信息
if cfg.Verbose
    fprintf('\n================= CoFly 真·实时多机 HIL 初始化完成 =================\n');
    fprintf('飞控数量     : %d (COFLY_AIRCRAFT_COUNT)\n',n);
    fprintf('工作目录     : %s\n', pkgRoot);
    fprintf('当前模式     : %s -> 模型 %s.slx\n', controlSource, modelName);
    if strcmp(controlSource, 'rc_test')
        fprintf('模式用途     : 50 Hz USB 遥控器轴号/正反/PWM(1000~2000us) 标定（不连飞控板）\n');
        fprintf('通道映射     : AxisMap=%s | AxisSign=%s\n', ...
            mat2str(vars.CL_RC_AxisMap.'), mat2str(vars.CL_RC_AxisSign.'));
        fprintf('下一步操作   : 在 Test_RC_Joystick 窗口点绿色 Run，拨动遥控器观察右侧 Display！\n');
    else
        if flexible
            fprintf('flexible      : %.3f s，2 ms 广义 α，油门延迟 10 ms，时间常数 15 ms\n',vars.CL_RT_StopTime);
        else
            fprintf('仿真时长     : %.3f s（2 ms 步长 / RK4）\n', ...
            vars.CL_RT_StopTime);
            fprintf('外环制导     : CL_RT_GuidanceMode = %d（0=直通控制 | 1=L1+TECS外环占位接口）\n', ...
            vars.CL_RT_GuidanceMode);
        end
        if strcmp(controlSource, 'script')
            fprintf('脚本工况     : %s（%s）\n', cfg.ScenarioMode, scenarioSpec.Description);
        else
            fprintf('遥控映射     : AxisMap=%s | AxisSign=%s | CH5=%.1f\n', ...
                mat2str(vars.CL_RC_AxisMap.'), mat2str(vars.CL_RC_AxisSign.'), vars.CL_RC_DefaultNorm(5));
        end
        fprintf('实时限速     : EnablePacing = %s（on 按 1.0x 目标限速，off 不限速）\n', ...
            vars.CL_RT_EnablePacing);
        fprintf('原始报文抓包 : RecordRawPackets = %d（0=精简高速可跑600s | 1=全量逐包诊断限60s）\n', ...
            vars.CL_RT_RecordRawPackets);
        fprintf('网络端点 (%s): PC=%s:%d <-> Boards=%s:%d\n', ...
            endpointMode, net.PC, net.PwmPort, strjoin(net.Boards,'/'), net.BoardPort);
        if ~isempty(fieldnames(vars.CL_RT_FlightParams))
            fprintf('虚拟参数导入 : 初始化加载 %d 份参数，运行中由地面站调参。%s\n',n,vars.CL_RT_ParamDir)
            fprintf('HIL 固件始终关闭 usb_commandlink_debug 和 usb_sensorlink_debug。\n')
        elseif strcmp(endpointMode,'bench')
            fprintf('虚拟参数导入 : 关，使用各板自身的参数。\n')
        end
        if strcmp(endpointMode,'sil')
            if ~cfg.VirtualParamImport
                fprintf('虚拟参数导入 : 关，使用主代码编译时默认参数。\n')
            end
            fprintf('下一步操作   : 点击绿色 Run，自动启动和停止 %d 个本机 C++ 飞控实例。\n',n)
        elseif cfg.AutoStartMock && strcmp(endpointMode,'loopback')
            fprintf('注意：Python 回环使用预设 PWM，不运行飞控控制律。判断滚转跟踪请使用 sil 或 bench。\n')
            fprintf('下一步操作   : 点击绿色 Run，将自动启动和停止 Python 模拟器。\n')
        else
            fprintf('下一步操作   : 确认对端就绪后点击绿色 Run。\n')
        end
    end
    fprintf('===================================================================\n\n');
end

end

%% ========================================================================
%  本地辅助函数：更新模型内部原生 UDP 块的 IP 与端口
% =========================================================================
function updateUdpEndpoints(modelName, net)
sub = [modelName '/UDP_transaction_at_2ms'];
rxBlk = [sub '/UDP Receive'];
setIfDifferent(rxBlk, 'localURL', quoteStr(net.PC));
setIfDifferent(rxBlk, 'localPort', num2str(net.PwmPort));
setIfDifferent(rxBlk, 'remoteURL', quoteStr(net.FilterIP));
setIfDifferent(rxBlk, 'remotePort', num2str(net.BoardPort));

boardChars = 'ABCDEFG';
for b = 1:numel(net.Boards)
    txBlk = sprintf('%s/UDP Send %c loopback/UDP Send', sub, boardChars(b));
    setIfDifferent(txBlk, 'localURL', quoteStr(net.PC));
    setIfDifferent(txBlk, 'localPort', num2str(net.PwmPort));
    setIfDifferent(txBlk, 'remoteURL', quoteStr(net.Boards{b}));
    setIfDifferent(txBlk, 'remotePort', num2str(net.BoardPort));
end
end

function setIfDifferent(blk, paramName, targetVal)
curr = get_param(blk, paramName);
if ~strcmp(char(curr), char(targetVal))
    set_param(blk, paramName, char(targetVal));
end
end

function s = quoteStr(txt)
s = ['''' char(txt) ''''];
end

function pacingMode = resolvePacingSetting(setting, controlSource)
if islogical(setting)
    if setting
        pacingMode = 'on';
    else
        pacingMode = 'off';
    end
    return;
end
key = lower(strtrim(char(setting)));
switch key
    case 'on'
        pacingMode = 'on';
    case 'off'
        pacingMode = 'off';
    case 'auto'
        if strcmp(controlSource, 'rc_joystick')
            pacingMode = 'on';
        else
            pacingMode = 'off';
        end
    otherwise
        error('CoFlyRT:InvalidPacing', 'EnableRealTimePacing 仅支持 ''auto'' | ''on'' | ''off''。');
end
end

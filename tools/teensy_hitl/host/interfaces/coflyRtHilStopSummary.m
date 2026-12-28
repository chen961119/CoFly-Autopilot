function coflyRtHilStopSummary(modelName)
%COFLYRTHILSTOPSUMMARY 实时版 HIL 仿真结束（StopFcn）状态与性能自动汇总函数。
%
% 说明：
%   用于 multibody 和 flexible 脚本、遥控器模型的 StopFcn。
%   无论正常跑完、手工点 Stop 还是错误中止，均安全打印：
%     1) 会话号、提交拍数、动力学推进步数、ABORT 退出掩码；
%     2) 墙钟总耗时、实时倍率、单步均值/P95/最大耗时、协议与动力学分段均值；
%     3) 终态各机姿态、空速及末拍 PWM 输出；
%     4) 若 CL_RT_AutoSaveLog=true 且运行完整或有有效拍数，则自动保存精简日志到 runs/。

try
    if nargin < 1 || isempty(modelName)
        modelName = bdroot;
    end

    assignin('base','CoFlyFlightLogs',struct('Model',char(modelName),'Files',{{}}))
    hasTrace = evalin('base', 'exist(''CoFlyLockstepTrace'', ''var'')');
    if ~hasTrace
        fprintf('[%s] 未检测到 CoFlyLockstepTrace（可能尚未开始通信阶段即被停止）。\n', char(modelName));
        return;
    end

    flexible = startsWith(char(modelName),'CoFly_flexible_');
    tr = evalin('base', 'CoFlyLockstepTrace');
    count=size(tr.PwmUs,2);
    nDone = double(tr.Completed);
    nTarget = double(tr.TargetSteps);
    nPlant = double(tr.PlantSteps);

    fprintf('\n=================== CoFly 实时 HIL 运行结果摘要 ===================\n');
    fprintf('模型名称     : %s\n', char(modelName));
    endpoint='unknown';
    if evalin('base','exist(''CL_RT_EndpointMode'',''var'')')
        endpoint=evalin('base','CL_RT_EndpointMode');
    end
    fprintf('网络端点     : %s\n',endpoint)
    if isfield(tr,'VirtualParamMask') && tr.VirtualParamMask
        fprintf('虚拟参数确认 : %d（%d 表示全部飞控确认）\n',tr.VirtualParamMask,2^count-1)
    end
    fprintf('协议会话号   : %u (0x%08X)\n', uint32(tr.Session), uint32(tr.Session));
    fprintf('完成拍数     : %d / %d（Plant推进 %d 步）\n', nDone, nTarget, nPlant);
    fprintf('退出 / 异常  : ABORT掩码=%d (%d=全确认) | 丢弃=%d | 重复=%d\n', ...
        double(tr.Aborted), 2^count-1, double(tr.Rejected), double(tr.Duplicates));
    if ~isempty(tr.Failure)
        fprintf('故障信息     : Step %d, Phase %d -> %s\n', ...
            double(tr.FailingStep), double(tr.FailingPhase), char(tr.Failure));
    end

    if nDone > 0 && ~isempty(tr.ClosedLoopMs)
        w = double(tr.ClosedLoopMs(1:max(1, min(nDone, numel(tr.ClosedLoopMs)))));
        validMask = w > 0;
        if any(validMask)
            wv = w(validMask);
            tickValid = double(tr.TickMs(validMask));
            plantValid = double(tr.PlantMs(validMask));
            logicalS = nDone * 0.002;
            if ~isempty(tr.TickAt)
                wallS = double(tr.TickAt(end)) + w(end) * 1e-3;
            else
                wallS = sum(wv) * 1e-3;
            end
            rtRatio = logicalS / max(wallS, 1e-9);
            sortedW = sort(wv);
            p95Idx = max(1, min(numel(sortedW), ceil(0.95 * numel(sortedW))));
            p95Val = sortedW(p95Idx);
            fprintf('逻辑 / 墙钟  : %.3f s / %.3f s（实时倍率 %.2fx）\n', logicalS, wallS, rtRatio);
            fprintf('单步整拍耗时 : 均值=%.3f ms | P95=%.3f ms | 最大=%.3f ms | >2ms拍数=%d (%.1f%%)\n', ...
                mean(wv), p95Val, max(wv), nnz(wv > 2.0), 100.0 * nnz(wv > 2.0) / numel(wv));
            fprintf('分段耗时均值 : UDP通信=%.3f ms + 提交后推进与调度=%.3f ms\n', ...
                mean(tickValid), mean(plantValid));
        end

        lastPwm = round(double(tr.PwmUs(:,:,end)));
        for k=1:count
            fprintf('末拍 PWM (us) %c = %s\n',64+k,mat2str(lastPwm(:,k)'));
        end
    end

    if flexible || count~=3
        prefix='Fleet'; if flexible,prefix='Flexible';end
        wireLast=evalin('base',[prefix 'FinalWire']);
        w=reshape(wireLast,7,count);
        fprintf('终态滚转 (deg) %s，空速 (m/s) %s\n',mat2str(w(1,:),5),mat2str(w(7,:),5))
    else
        wireLast = readLastVectorFromBase('CoFlyState');
        xLast = readLastVectorFromBase('xLog');
        if numel(wireLast)>=21
            w=reshape(wireLast(1:21),7,3);
            fprintf('终态滚转 (deg) %s，空速 (m/s) %s\n',mat2str(w(1,:),5),mat2str(w(7,:),5))
        end
        if numel(xLast)>=16
            fprintf('终态铰链角   : eta_AB=%.3f° | eta_AC=%.3f°\n',rad2deg(xLast(7)),rad2deg(xLast(8)));
        end
    end

    % 自动保存精简运行记录
    autoSave = evalin('base', 'exist(''CL_RT_AutoSaveLog'', ''var'') && logical(CL_RT_AutoSaveLog)');
    pkgRootExists = evalin('base', 'exist(''CL_RT_PkgRoot'', ''var'')');
    if autoSave && pkgRootExists && nDone > 0
        pkgRoot = evalin('base', 'CL_RT_PkgRoot');
        runsDir = getenv('COFLY_RUN');
        if isempty(runsDir),runsDir = fullfile(pkgRoot, 'runs');end
        if ~isfolder(runsDir)
            mkdir(runsDir);
        end
        if isinf(tr.TargetSteps)
            live=evalin('base','CL_RT_Live');
            files=arrayfun(@(k)fullfile(live{2},char(64+k),'datalog.csv'),1:count,'UniformOutput',false);
            if tr.StreamError,warning('CoFly:Log','持续记录写入失败，请检查磁盘空间。');end
            fprintf('Logger CSV   : %s   诊断窗口首拍 %d\n',live{2},tr.FirstRecordedStep)
        else
            files=coflySaveFlightLogs(tr,runsDir,endpoint);
        end
        assignin('base','CoFlyFlightLogs',struct('Model',char(modelName),'Files',{files}))
        stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
        savePath = fullfile(runsDir, sprintf('rt_run_%s_sid%u.mat', stamp, uint32(tr.Session)));
        saveStruct = struct();
        saveStruct.ModelName = char(modelName);
        saveStruct.Endpoint = endpoint;
        if evalin('base','exist(''CL_RT_FlightParams'',''var'')')
            saveStruct.FlightParams = evalin('base','CL_RT_FlightParams');
        end
        saveStruct.Trace = tr;
        if evalin('base','exist(''CoFlyParameterChanges'',''var'')')
            saveStruct.InitialFlightParams=evalin('base','CL_RT_InitialParams');
            saveStruct.ParameterChanges=evalin('base','CoFlyParameterChanges');
        end
        if flexible
            saveStruct.FinalWire = wireLast;
            saveStruct.FinalState = evalin('base','FlexibleFinal');
        elseif count~=3
            saveStruct.FinalWire=wireLast;
            saveStruct.FinalState=evalin('base','FleetFinal');
        elseif evalin('base', 'exist(''out'', ''var'')')
            outObj = evalin('base', 'out');
            saveStruct.SimOut = outObj;
        elseif evalin('base', 'exist(''xLog'', ''var'')')
            saveStruct.xLog = evalin('base', 'xLog');
        end
        save(savePath, '-struct', 'saveStruct', '-v7.3');
        fprintf('结果已归档   : %s\n', savePath);
    end

    fprintf('===================================================================\n\n');
catch summaryErr
    fprintf('[CoFlyRT] StopFcn 状态汇总提示：%s\n', summaryErr.message);
end

end

function vec = readLastVectorFromBase(sigName)
vec = [];
try
    raw = [];
    if evalin('base', ['exist(''' sigName ''', ''var'')'])
        raw = evalin('base', sigName);
    elseif evalin('base', 'exist(''out'', ''var'')')
        outObj = evalin('base', 'out');
        if isa(outObj, 'Simulink.SimulationOutput') || isstruct(outObj)
            try
                raw = outObj.get(sigName);
            catch
                if isprop(outObj, sigName) || isfield(outObj, sigName)
                    raw = outObj.(sigName);
                elseif strcmp(sigName, 'CoFlyState') && (isprop(outObj, 'yout') || isfield(outObj, 'yout'))
                    try
                        youtObj = outObj.yout;
                        if isa(youtObj, 'Simulink.SimulationData.Dataset')
                            el = youtObj.getElement('CoFlyState');
                            if ~isempty(el)
                                raw = el.Values;
                            end
                        end
                    catch
                        raw = [];
                    end
                end
            end
        end
    end
    if isempty(raw)
        return;
    end
    data = unwrapTimeseriesData(raw);
    if isempty(data)
        return;
    end
    nd = ndims(data);
    if nd == 2
        vec = double(data(end, :)).';
    elseif nd == 3
        vec = double(data(:, :, end));
        vec = vec(:);
    end
catch
    vec = [];
end
end

function data = unwrapTimeseriesData(raw)
if isa(raw, 'timeseries')
    data = raw.Data;
    if ndims(data) == 3 && size(data, 3) > 1
        return;
    end
elseif isa(raw, 'Simulink.SimulationData.Signal')
    data = unwrapTimeseriesData(raw.Values);
elseif isstruct(raw) && isfield(raw, 'signals') && isfield(raw.signals, 'values')
    data = raw.signals.values;
elseif isnumeric(raw)
    data = raw;
else
    data = [];
end
end

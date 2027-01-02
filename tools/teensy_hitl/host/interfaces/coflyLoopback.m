function coflyLoopback(action,model)
% Own at most one local simulator. Never enumerate hardware or stop other services.
persistent process owner
if strcmp(action,'stop')
    if ~isempty(process) && strcmp(owner,model)
        stopOwned(process)
        process=[]; owner='';
    end
    return
end
assert(strcmp(action,'start'))
endpoint=evalin('base','CL_RT_EndpointMode');
assert(ismember(endpoint,{'loopback','sil'}),'CoFly:Endpoint','仅本机模式可自动启动模拟器。')
plant=evalin('base','CL_RT_Plant');
n=coflyAircraftCount(plant);
assert(startsWith(model,sprintf('CoFly_%s_%d_RT',plant,n)) && evalin('base','CL_RT_Count')==n,...
    'CoFly:Configuration','当前模型、主宏或对象不一致。请运行 buildHIL 和 initHIL。')
if ~isempty(process)
    assert(process.HasExited,'CoFly:Busy','已有模型 %s 正在使用本机回环。',owner)
    process.Dispose();process=[];
end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
runs=getenv('COFLY_RUN');
if isempty(runs),runs=fullfile(root,'runs');end
if ~isfolder(runs),mkdir(runs);end
folder=tempname(runs);mkdir(folder)
ready=fullfile(folder,'ready');
info=System.Diagnostics.ProcessStartInfo();
info.FileName=coflyPython();
info.WorkingDirectory=pwd;
info.UseShellExecute=false;
info.CreateNoWindow=true;
info.RedirectStandardError=true;
if strcmp(endpoint,'sil')
    script=fullfile(root,'host','sil','sil_boards.py');
    info.Arguments=sprintf('-B "%s" --ready-file "%s" --output "%s" --count %d',...
        script,ready,fullfile(folder,'sil.json'),n);
    profiles=evalin('base','CL_RT_ParamDir');
    if n==3 && ~isempty(profiles)
        info.Arguments=[char(info.Arguments) sprintf(' --params "%s"',profiles)];
    end
else
    script=fullfile(root,'host','mock','mock_boards.py');
    mode='preset';
    if strcmp(plant,'flexible'),mode='trim';end
    info.Arguments=sprintf('-B "%s" --ready-file "%s" --output "%s" --mode %s --max-sessions 1 --timeout 3600',...
        script,ready,fullfile(folder,'mock_loopback.json'),mode);
end
p=System.Diagnostics.Process.Start(info);
try
    start=tic;
    while ~isfile(ready) || ~strcmp(fileread(ready),'READY')
        if p.HasExited
            error('CoFly:Mock','Python 回环启动失败，请检查端口和错误信息。%s',char(p.StandardError.ReadToEnd()))
        end
        assert(toc(start)<15,'CoFly:Mock','15 秒内模拟器未就绪。')
        pause(.03)
    end
catch ex
    stopOwned(p)
    rethrow(ex)
end
process=p;owner=model;
fprintf('READY  %d 机 %s  %s\n',n,endpoint,folder)
end

function stopOwned(p)
% Give ABORT time to flush JSON. Only terminate this callback's own child.
if ~p.WaitForExit(int32(1200)) && ~p.HasExited
    p.Kill();p.WaitForExit();
end
p.Dispose();
end

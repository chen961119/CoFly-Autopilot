function coflyBeginRun
% Run uses the in-memory profile prepared by initHIL. Only ground station
% acknowledgements can advance the saved baseline between runs.
evalin('base','clear CoFlyLockstepTrace')
assignin('base','CL_RT_RunFiles',evalin('base','CL_RT_VirtualFiles'))
assignin('base','CL_RT_InitialParams',evalin('base','CL_RT_FlightParams'))
assignin('base','CoFlyParameterChanges',cell(0,4))
live=evalin('base','CL_RT_Live');
live{2}='';
if evalin('base','isinf(CL_RT_StopTime) && CL_RT_AutoSaveLog')
    runs=getenv('COFLY_RUN');
    if isempty(runs),runs=fullfile(evalin('base','CL_RT_PkgRoot'),'runs');end
    if ~isfolder(runs),mkdir(runs);end
    [~,id]=fileparts(tempname(runs));
    stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
    folder=fullfile(runs,[evalin('base','CL_RT_EndpointMode') '_' stamp '_' id]);
    for k=1:evalin('base','CL_RT_Count')
        [ok,msg]=mkdir(fullfile(folder,char(64+k))); assert(ok,'%s',msg)
    end
    live{2}=folder;
end
assignin('base','CL_RT_Live',live)
end

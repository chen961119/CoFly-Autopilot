function coflyEndRun
% Finite sessions normally complete ABORT in the model. A manual Stop skips
% that transaction. Use a separate socket to close the same SID.
try
    if ~evalin('base','exist(''CoFlyLockstepTrace'',''var'')'),return;end
    tr=evalin('base','CoFlyLockstepTrace');
    n=size(tr.PwmUs,2);
    if tr.Aborted==2^n-1 || ~tr.Completed,return;end
    script=fullfile(fileparts(mfilename('fullpath')),'end_session.py');
    endpoint=evalin('base','CL_RT_EndpointMode');
    [status,value]=system(sprintf('"%s" -B "%s" %s %u %u',coflyPython(),script,endpoint,tr.Session,n));
    if status==0 && isfinite(str2double(value))
        tr.Aborted=bitor(tr.Aborted,str2double(value));
        assignin('base','CoFlyLockstepTrace',tr);
    end
    if tr.Aborted~=2^n-1,warning('CoFly:Abort','部分飞控未确认退出，%s',value);end
catch err
    warning('CoFly:Abort','手动停止后未确认退出，%s',err.message)
end
end

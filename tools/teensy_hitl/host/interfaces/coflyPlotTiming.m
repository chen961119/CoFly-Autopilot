function coflyPlotTiming(model)
if ~strcmp(get_param(model,'SimulationStatus'),'stopped') || ...
        ~evalin('base','exist(''CoFlyLockstepTrace'',''var'') && exist(''CoFlyFlightLogs'',''var'')')
    warndlg('请先完成仿真。','计算耗时');return
end
last=evalin('base','CoFlyFlightLogs');
tr=evalin('base','CoFlyLockstepTrace');
if ~strcmp(last.Model,model) || ~tr.Completed,warndlg('请先运行本模型。','计算耗时');return;end
t=(tr.Completed-numel(tr.TickMs):tr.Completed-1)*0.002;
figure('Name','CoFly · 计算耗时','NumberTitle','off')
tiledlayout(3,1,'TileSpacing','compact')
a(1)=nexttile;plot(t,tr.ClosedLoopMs);yline(2,'--','2 ms');grid on;ylabel('整拍 (ms)')
a(2)=nexttile;plot(t,[tr.TickMs(:) tr.PlantMs(:)]);legend('UDP','提交后推进与调度');grid on;ylabel('分项 (ms)')
a(3)=nexttile;stairs(t,sum(max(0,double(tr.PhaseAttempts)-1),2));grid on;ylabel('本拍重试次数');xlabel('仿真时间 (s)')
linkaxes(a,'x')
end

function coflyOpenFlightLogs(model)
% 模型按钮只启动分析工具，不修改模型或触发下一次仿真。
if nargin<1,model=bdroot;end
if ~strcmp(get_param(model,'SimulationStatus'),'stopped')
    warndlg('请在本次仿真停止并写完日志后打开。','飞控日志');return
end
files={};
if evalin('base','exist(''CoFlyFlightLogs'',''var'')')
    last=evalin('base','CoFlyFlightLogs');
    if strcmp(last.Model,model),files=last.Files;end
end
if isempty(files) || ~all(cellfun(@isfile,files))
    warndlg('没有本模型的可用日志。请启用 AutoSaveLog，完成一次 SIL 或 HIL 运行。','飞控日志');return
end
tools=fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
app=fullfile(tools,'flight_data_browser');
python=fullfile(app,'.venv','Scripts','pythonw.exe');
if isfile(python)
    args={python,fullfile(app,'main.py'),files{:}};
else
    args={'cmd.exe','/d','/c','start.cmd',files{:}};
end
command=java.util.ArrayList;
for i=1:numel(args),command.add(java.lang.String(args{i}));end
process=java.lang.ProcessBuilder(command);
process.directory(java.io.File(app));
process.start();
end

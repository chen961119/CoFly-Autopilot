function files=coflySaveFlightLogs(tr,folder,endpoint)
% 只导出所有飞机共同提交的 50 Hz 行，列名、列序和数值精度与 Logger 一致。
files={};
if ~isfield(tr,'FlightLog') || isempty(tr.FlightLog),return;end
[width,n,samples]=size(tr.FlightLog);
assert(width==numel(tr.FlightLogColumns) && samples==ceil(tr.Completed/10))
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
base=fullfile(folder,sprintf('%s_%s_sid%u',endpoint,stamp,uint32(tr.Session)));
assert(~isfolder(base),'CoFlyRT:LogCollision','结果目录已存在，拒绝覆盖 %s',base)
formats=repmat({'%.6f'},1,width);
formats(tr.FlightLogInteger)={'%.0f'};
pattern=[strjoin(formats,',') '\r\n'];
for id=1:n
    dest=fullfile(base,char(64+id));
    [ok,msg]=mkdir(dest);assert(ok,'%s',msg)
    file=fullfile(dest,'datalog.csv');
    [fid,msg]=fopen(file,'wb');assert(fid>=0,'%s',msg)
    closer=onCleanup(@()fclose(fid));
    fprintf(fid,'%s\r\n',strjoin(tr.FlightLogColumns,','));
    fprintf(fid,pattern,reshape(tr.FlightLog(:,id,:),width,samples));
    [msg,err]=ferror(fid);assert(~err,'%s',msg)
    clear closer
    files{id}=file; %#ok<AGROW>
end
fprintf('Logger CSV   : %s    %d 机 × %d 行\n',base,n,samples)
end

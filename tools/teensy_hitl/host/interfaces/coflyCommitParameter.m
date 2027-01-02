function [active,saved]=coflyCommitParameter(id,record,step,enabled)
% One validated firmware acknowledgement. Preserve RAM-only edits separately
% so enabling storage later cannot silently persist a previous experiment.
parts=regexp(record,'^([A-Za-z]\w*):(float|int)=([-+0-9.eE]+)$','tokens','once');
assert(~isempty(parts) && isfinite(str2double(parts{3})),'Invalid parameter acknowledgement')
saved=false;
name=parts{1}; letter=char(64+id);
files=evalin('base','CL_RT_RunFiles');
active=column(files,id);
toggle=strcmp(name,'sd_param_save_enabled');
if ~toggle
    active=patch(active,record);
    assignin('base','CL_RT_RunFiles',replaceColumn(files,id,active))
end
changes=evalin('base','CoFlyParameterChanges');
changes(end+1,:)={step,letter,record,false};
assignin('base','CoFlyParameterChanges',changes)
if ~enabled || toggle,return;end
try

    baseline=evalin('base','CL_RT_VirtualFiles');
    old=column(baseline,id);
    updated=patch(old,record);
    folder=fullfile(evalin('base','CL_RT_ParamDir'),letter);
    path=fullfile(folder,'params.cfg');
    % Compare against the accepted revision. Never import or overwrite hand edits.
    assert(isequal(readBytes(path),old),'Parameter file changed outside this session')
    temp=[tempname(folder) '.tmp'];
    cleanup=onCleanup(@()discard(temp));
    [fid,msg]=fopen(temp,'wb');assert(fid>=0,'%s',msg)
    n=fwrite(fid,updated,'uint8');status=fclose(fid);
    assert(status==0 && n==numel(updated) && isequal(readBytes(temp),updated),'Parameter write failed')
    opts=javaArray('java.nio.file.CopyOption',2);
    opts(1)=java.nio.file.StandardCopyOption.ATOMIC_MOVE;
    opts(2)=java.nio.file.StandardCopyOption.REPLACE_EXISTING;
    java.nio.file.Files.move(java.io.File(temp).toPath(),java.io.File(path).toPath(),opts);
    baseline=replaceColumn(baseline,id,updated);
    params=evalin('base','CL_RT_FlightParams');
    params.(letter).(name)=str2double(parts{3});
    assignin('base','CL_RT_FlightParams',params)
    assignin('base','CL_RT_VirtualFiles',baseline)
    changes{end,4}=true;
    assignin('base','CoFlyParameterChanges',changes)
    saved=true;
catch err
    % The board already accepted this value. Keep reporting the real RAM
    % state and prevent further saves to the affected profile this run.
    warning('CoFly:LocalSave','%s 机已生效，未保存到电脑。%s',letter,err.message)
end
end

function bytes=column(files,id)
bytes=files(:,id); bytes=bytes(bytes~=0);
end
function files=replaceColumn(files,id,bytes)
files(:,id)=0;
files(1:numel(bytes),id)=bytes;
end
function bytes=patch(bytes,record)
body=char(bytes(1:end-15).');
key=record(1:find(record=='=',1));
% Rename the two tracking-model fields without changing their stored values.
body=regexprep(body,'(?m)^ibs_roll_max_accel:float=','ibs_roll_angle_jerk:float=');
body=regexprep(body,'(?m)^ibs_roll_max_jerk:float=','ibs_roll_rate_jerk:float=');
if strcmp(key,'ibs_roll_eff:float=')
    % A write to the new local field also retires all legacy per-position rows.
    body=regexprep(body,'(?m)^ibs_roll_eff_[abc]:float=[^\n]+\n','');
end
expr=['(?m)^' key '[^\n]+$'];
matches=regexp(body,expr);
% Older profiles omitted fixed gains, model settings and limits.
optional={'ibs_roll_eff','ibs_roll_segment_length_m','indi_pitch_eff_ref_mps', ...
    'roll_pid_rate_limit_dps','pitch_pid_rate_limit_dps', ...
    'indi_pitch_angle_gain','indi_pitch_ff_limit_dps','indi_pitch_q_limit_dps', ...
    'ibs_roll_k1','ibs_roll_k2','ibs_roll_angle_jerk','ibs_roll_angle_h_s', ...
    'ibs_roll_rate_jerk','ibs_roll_rate_h_s'};
if isempty(matches) && (any(strcmp(key,strcat(optional,':float='))) || ...
        ~isempty(regexp(key,'^RC[5-8]_TUNE_((KEY|LEVELS):int|(LOW|HIGH):float)=$','once')))
    % Materialize a missing control parameter or inactive RC binding.
    count=numel(strfind(body,newline))-2;
    body=regexprep(body,'(?m)^COUNT=[0-9]+$',sprintf('COUNT=%d',count+1));
    body=[body record newline];
else
    assert(numel(matches)==1,'Parameter missing from active profile')
    body=regexprep(body,expr,record);
end
crc=java.util.zip.CRC32();crc.update(typecast(uint8(body),'int8'));
bytes=uint8([body sprintf('CRC32=%08x\n',crc.getValue())]).';
assert(numel(bytes)<=16384,'Parameter file too large')
end
function bytes=readBytes(path)
[fid,msg]=fopen(path,'rb');assert(fid>=0,'%s',msg)
cleanup=onCleanup(@()fclose(fid));
bytes=fread(fid,32773,'*uint8');
if numel(bytes)>=3 && isequal(bytes(1:3),uint8([239;187;191])),bytes=bytes(4:end);end
bytes=uint8(strrep(char(bytes.'),sprintf('\r\n'),newline)).';
end
function discard(path)
if isfile(path),delete(path);end
end

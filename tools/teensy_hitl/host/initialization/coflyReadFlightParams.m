function [params,files]=coflyReadFlightParams(folder,n)
% 按机号读取 A/params.cfg、B/params.cfg 等。CRC 按原始字节计算。
params=struct();
files=zeros(16384,n,'uint8');
maxBytes=0;
for id=1:n
    name=char(64+id);
    file=fullfile(folder,name,'params.cfg');
    [fid,msg]=fopen(file,'rb');
    assert(fid>=0,'CoFlyRT:ParamFile','无法读取 %s，%s',file,msg)
    closeFile=onCleanup(@()fclose(fid));
    bytes=fread(fid,16385,'*uint8');
    clear closeFile
    assert(numel(bytes)<=16384,'CoFlyRT:ParamSize','%s 超过 16 KiB。',file)
    files(1:numel(bytes),id)=bytes;
    maxBytes=max(maxBytes,numel(bytes));
    text=char(bytes.');
    footer=regexp(text,'\nCRC32=([0-9a-fA-F]{8})\n$','tokens','once');
    assert(~isempty(footer),'CoFlyRT:ParamFormat','%s 缺少 CRC32 尾行。',file)
    body=bytes(1:end-15);
    crc=java.util.zip.CRC32();
    crc.update(typecast(body,'int8'));
    assert(double(crc.getValue())==hex2dec(footer{1}),'CoFlyRT:ParamCRC',...
        '%s 的 CRC32 校验失败，请使用未经编辑的原始文件。',file)
    lines=splitlines(char(body.'));
    header=sprintf('COFLY_PARAMS AIRCRAFT_COUNT=%d AIRCRAFT_ID=%d',n,id);
    assert(numel(lines)>=4 && strcmp(lines{1},header),'CoFlyRT:ParamIdentity',...
        '%s 的机数或机号不匹配，应为 %s。',file,header)
    rows=lines(3:end-1);
    assert(strcmp(lines{2},sprintf('COUNT=%d',numel(rows))),'CoFlyRT:ParamCount',...
        '%s 的 COUNT 与实际参数项数不一致。',file)
    values=struct();
    for k=1:numel(rows)
        parts=regexp(rows{k},'^([a-zA-Z]\w*):(float|int)=([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)$','tokens','once');
        assert(~isempty(parts) && isvarname(parts{1}) && ~isfield(values,parts{1}),...
            'CoFlyRT:ParamRecord','%s 第 %d 行参数格式错误或名称重复。',file,k+2)
        value=str2double(parts{3});
        if strcmp(parts{2},'int')
            valid=value==double(int32(value));
        else
            valid=isfinite(single(value));
        end
        assert(valid,'CoFlyRT:ParamValue','%s 第 %d 行参数值超出范围。',file,k+2)
        values.(parts{1})=value;
    end
    params.(name)=values;
end
files=files(1:maxBytes,:);
end

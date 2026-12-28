function [params,files]=coflyReadFlightParams(folder,n)
% 按机号读取仿真参数。仅初始化时读取并验证，禁止悄悄接受无效校验。
params=struct();
limit=16384;
files=zeros(limit,n,'uint8');
maxBytes=0;
for id=1:n
    name=char(64+id);
    file=fullfile(folder,name,'params.cfg');
    [fid,msg]=fopen(file,'rb');
    assert(fid>=0,'CoFlyRT:ParamFile','无法读取 %s，%s',file,msg)
    closeFile=onCleanup(@()fclose(fid));
    % 编辑器可能保存为 UTF-8 BOM 或 CRLF。板端协议只接受 LF。
    bytes=fread(fid,2*limit+4,'*uint8');
    clear closeFile
    if numel(bytes)>=3 && isequal(bytes(1:3),uint8([239;187;191]))
        bytes=bytes(4:end);
    end
    body=strrep(char(bytes.'),sprintf('\r\n'),newline);
    expected=regexp(body,'\nCRC32=([0-9a-fA-F]{8})\n?$','tokens','once');
    assert(~isempty(expected),'CoFlyRT:ParamCRC','%s 缺少有效 CRC32。',file)
    body=regexprep(body,'\nCRC32=[0-9a-fA-F]{8}\n?$','');
    if ~endsWith(body,newline),body=[body newline];end
    assert(numel(body)+15<=limit,'CoFlyRT:ParamSize','%s 发送文件超过 16 KiB。',file)
    lines=splitlines(body);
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
    crc=java.util.zip.CRC32();
    crc.update(typecast(uint8(body),'int8'));
    assert(hex2dec(expected{1})==crc.getValue(),'CoFlyRT:ParamCRC','%s CRC32 不匹配。请恢复已校验的参数表。',file)
    payload=uint8([body sprintf('CRC32=%08x\n',crc.getValue())]);
    files(1:numel(payload),id)=payload;
    maxBytes=max(maxBytes,numel(payload));
    params.(name)=values;
end
files=files(1:maxBytes,:);
end

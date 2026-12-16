function n=coflyAircraftCount(plant)
% 启动时重新读取主工程。仅隔离回归使用运行目录中的头文件快照。
if nargin<1, plant='multibody'; end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
file=fullfile(root,'..','..','src','config','aircraft_config.h');
if strcmp(getenv('COFLY_VERIFY_HEADER'),'1') && strcmpi(pwd,getenv('COFLY_RUN')) && ...
        startsWith(lower(pwd),lower(fullfile(root,'runs',filesep)))
    file=fullfile(pwd,'aircraft_config.h');
end
txt=regexprep(fileread(file),'(?s)/\*.*?\*/','');
m=regexp(txt,'(?m)^[ \t]*#[ \t]*define[ \t]+COFLY_AIRCRAFT_COUNT[ \t]+([1-9]\d*)[ \t]*(?://[^\r\n]*)?\r?$','tokens');
assert(numel(m)==1,'CoFlyRT:Count','%s 应有一个十进制整数定义 COFLY_AIRCRAFT_COUNT',file)
n=str2double(m{1}{1});
assert(~strcmpi(plant,'flexible') || ismember(n,[3 5]),'CoFlyRT:FlexibleCount',...
    'flexible 不支持 %d 机。仅 3、5 机有完整数据。',n)
assert(ismember(n,[1 3 4 5 7]),'CoFlyRT:Count','主代码不支持 %d 机。仅支持 1、3、4、5、7 机。',n)
end

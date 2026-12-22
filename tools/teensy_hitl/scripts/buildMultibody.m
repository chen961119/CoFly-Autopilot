function job=buildMultibody()
% 有输出时返回任务清单供 buildHIL 汇总进度，无输出时单独编译。
root=fileparts(fileparts(mfilename('fullpath')));
args={'-R2018a','-O',['-I' fullfile(matlabroot,'simulink','include')]};
mb=fullfile(root,'plants','multibody','cpp');
job.name='multibody';
job.args=[args {'-DNDEBUG',['-I' fullfile(mb,'include')],['-I' fullfile(mb,'matlab_bridge')],['-I' fullfile(mb,'third_party','eigen3')]}];
job.sources=dir(fullfile(mb,'src','*.cpp'));
job.targets={fullfile(mb,'mex','multibody_mex.cpp'),...
    fullfile(mb,'simulink','multibody_sfun.cpp'),...
    fullfile(mb,'simulink','fleet_sfun.cpp')};
if nargout==0
    compileHILMex(fullfile(root,'build'),job)
end
end

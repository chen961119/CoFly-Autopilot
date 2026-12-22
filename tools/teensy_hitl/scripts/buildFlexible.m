function job=buildFlexible()
% 有输出时返回任务清单供 buildHIL 汇总进度，无输出时单独编译。
root=fileparts(fileparts(mfilename('fullpath')));
src=fullfile(root,'plants','flexible');
args={'-R2018a','-O','-DNDEBUG','-DEIGEN_DONT_PARALLELIZE',...
    ['-I' fullfile(matlabroot,'simulink','include')],...
    ['-I' fullfile(root,'plants','multibody','cpp','third_party','eigen3')]};
cc=mex.getCompilerConfigurations('C++','Selected');
if isempty(cc), cc=mex.getCompilerConfigurations('C++','Installed'); end
if contains(cc(1).Name,'MinGW','IgnoreCase',true)
    args{end+1}='CXXFLAGS=$CXXFLAGS -std=c++17 -O3';
else
    args{end+1}='COMPFLAGS=$COMPFLAGS /std:c++17';
end
job.name='flexible';
job.args=args;
folders={'cases','FiniteElement','Formula','Iterator','Solver','Terms','Initialization'};
files=cellfun(@(sub) dir(fullfile(src,sub,'*.cpp')),folders,'UniformOutput',false);
job.sources=vertcat(files{:});
job.targets={fullfile(src,'mex','flexible_mex.cpp'),fullfile(src,'simulink','flexible_sfun.cpp')};
if nargout==0
    compileHILMex(fullfile(root,'build'),job)
end
end

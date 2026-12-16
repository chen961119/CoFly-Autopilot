function buildFlexible()
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'build');
if ~isfolder(out), mkdir(out); end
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
objects={};
for sub={'cases','FiniteElement','Formula','Iterator','Solver','Terms','Initialization'}
    for f=dir(fullfile(src,sub{1},'*.cpp'))'
        mex(args{:},'-c',fullfile(f.folder,f.name));
        [~,base]=fileparts(f.name);obj=dir([base '.o*']);
        objects{end+1}=obj(1).name;
    end
end
for name={'flexible_mex','flexible_sfun'}
    folder='mex';if endsWith(name{1},'sfun'),folder='simulink';end
    mex(args{:},'-outdir',out,fullfile(src,folder,[name{1} '.cpp']),objects{:});
end
end

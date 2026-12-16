function out = build_sfun(eigenRoot)
%BUILD_SFUN 编译 Simulink C MEX S-Function，复用同一套 C++ 核心。
% 调用：build_sfun('D:\Libraries\eigen-3.4.0')
% 注意：仅用于 MATLAB 进程内普通仿真，未提供独立代码生成/TLC。
cppRoot=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(cppRoot,'matlab_tests'));
if nargin<1, eigenRoot=[]; end
eigenRoot=mb_cpp_find_eigen(eigenRoot);
outDir=fullfile(cppRoot,'build','sfun');
if ~isfolder(outDir), mkdir(outDir); end
core=dir(fullfile(cppRoot,'src','*.cpp'));
files=cell(1,numel(core));
for k=1:numel(core)
    files{k}=fullfile(core(k).folder,core(k).name);
end
args=[{'-R2018a','-O'}, ...
      {['-I' fullfile(cppRoot,'include')], ...
       ['-I' fullfile(cppRoot,'matlab_bridge')], ...
       ['-I' eigenRoot]}, ...
       files, ...
       {fullfile(cppRoot,'simulink','multibody_sfun.cpp'),'-outdir',outDir,'-output','multibody_sfun'}];
mex(args{:});
addpath(outDir);
out=fullfile(outDir,['multibody_sfun.' mexext]);
fprintf('S-Function 已生成：%s\n',out);
end

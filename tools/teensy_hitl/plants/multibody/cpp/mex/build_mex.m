function out = build_mex(eigenRoot)
%BUILD_MEX 编译 MATLAB/C++ 一致性接口；原 MATLAB 核心保持只读。
% 先执行：mex -setup C++
% 然后：build_mex('D:\Libraries\eigen-3.4.0')
% 要求 MATLAB 当前版本支持所选 C++ 编译器。
cppRoot=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(cppRoot,'matlab_tests'));
if nargin<1, eigenRoot=[]; end
eigenRoot=mb_cpp_find_eigen(eigenRoot);
outDir=fullfile(cppRoot,'build','mex');
if ~isfolder(outDir), mkdir(outDir); end
core=dir(fullfile(cppRoot,'src','*.cpp'));
files=cell(1,numel(core));
for k=1:numel(core)
    files{k}=fullfile(core(k).folder,core(k).name);
end
% -R2018a：使用现代 C++ MEX API 的内存布局；-O：启用优化。
% 编译器的 C++14 选项因 MSVC/GCC/Clang 不同，避免写死 -std=c++14。
% 选用 MATLAB 支持 C++14 的编译器；若环境要求显式指定标准，按当前 mex -v 信息配置。
args=[{'-R2018a','-O'}, ...
      {['-I' fullfile(cppRoot,'include')], ...
       ['-I' fullfile(cppRoot,'matlab_bridge')], ...
       ['-I' eigenRoot]}, ...
      files, ...
      {fullfile(cppRoot,'mex','multibody_mex.cpp'),'-outdir',outDir,'-output','multibody_mex'}];
fprintf('MEX 编译输出目录：%s\n',outDir);
mex(args{:});
addpath(outDir);
out=fullfile(outDir,['multibody_mex.' mexext]);
fprintf('MEX 已生成：%s\n',out);
end

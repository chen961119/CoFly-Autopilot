function buildHIL()
%BUILDHIL 在本机从源码编译全部主机模块，按主代码机数生成并检查 Simulink 模型。
% 在 tools/teensy_hitl 中执行 buildHIL，再执行 initHIL。本入口不调用 PlatformIO。
root=fileparts(mfilename('fullpath'));
oldPath=path; original=pwd;
restore=onCleanup(@()restoreEnvironment(original,oldPath)); %#ok<NASGU>
addpath(root,fullfile(root,'scripts'),fullfile(root,'host','interfaces'),...
    fullfile(root,'host','initialization'),'-begin')
fprintf('[1/4] 检查运行环境与飞机数量\n')
assert(ispc && strcmp(mexext,'mexw64'),'CoFly:Platform','需要 Windows x64 MATLAB。')
assert(~isempty(ver('simulink')) && license('test','Simulink'),'CoFly:Simulink','需要安装并许可 Simulink。')
for lib={'dspnetwork','aerolibanimutils'}
    assert(~isempty(which(lib{1})),'CoFly:BlockLibrary',...
        '缺少 %s 模块库。请检查 DSP System Toolbox 和 Aerospace Blockset。',lib{1})
end
count=coflyAircraftCount();
fprintf('  COFLY_AIRCRAFT_COUNT = %d，MATLAB %s，%s\n',count,version('-release'),mexext)
for lang={'C','C++'}
    cc=mex.getCompilerConfigurations(lang{1},'Selected');
    if isempty(cc),cc=mex.getCompilerConfigurations(lang{1},'Installed');end
    assert(~isempty(cc),'CoFly:Compiler','缺少 %s 编译器，请安装支持的编译器并运行 mex -setup %s。',lang{1},lang{1})
    fprintf('  %s  %s\n',lang{1},cc(1).Name)
end
python=coflyPython();
compiler=cc(1).Details.CompilerExecutable;
out=fullfile(root,'build');
if ~isfolder(out), mkdir(out); end
work=fullfile(root,'_work');
if ~isfolder(work),mkdir(work);end
obj=tempname(work); mkdir(obj);
active=find_system('SearchDepth',0,'Type','block_diagram');
assert(~any(startsWith(active,{'CoFly_multibody_','CoFly_flexible_'})|strcmp(active,'Test_RC_Joystick')),...
    'CoFly:ModelOpen','请先保存并关闭打开的 HITL 模型再构建。')
% 编译只使用本次新建的对象文件。不要清空其他工程的 MEX 或关闭用户窗口。
clear cofly_rt_lockstep_sfun cofly_sequence_sfun surface_sfun servo_sfun multibody_mex multibody_sfun fleet_sfun flexible_mex flexible_sfun
cd(obj)
fprintf('[2/4] 编译 UDP 通信、舵面换算模块和 SIL 本机飞控\n')
udp.name='UDP/舵面';
udp.args={'-R2018a','-O',['-I' fullfile(matlabroot,'simulink','include')]};
udp.sources=[];
udp.targets={fullfile(root,'host','protocol','runtime','cofly_rt_lockstep_sfun.c'),...
    fullfile(root,'host','protocol','runtime','cofly_sequence_sfun.c'),...
    fullfile(root,'plants','surface_sfun.c'),...
    fullfile(root,'plants','multibody','cpp','simulink','servo_sfun.c')};
compileHILMex(out,udp)
status=system(sprintf('"%s" -B "%s" "%s"',python,fullfile(root,'host','sil','build.py'),compiler),'-echo');
assert(status==0,'CoFly:SILBuild','本机 SIL 编译失败，请检查上方 C++ 编译器输出。')
fprintf('[3/4] 编译 multibody 和 flexible 动力学模型\n')
compileHILMex(out,buildMultibody(),buildFlexible())
cd(original)
rehash
assert(count==coflyAircraftCount(),'CoFly:CountChanged','构建过程中机数已改变，请重新运行 buildHIL。')
fprintf('[4/4] 生成并检查 Simulink 模型\n')
buildHILModels()
fprintf('buildHIL 完成。运行 initHIL，然后在模型中点击 Run。\n')
end

function restoreEnvironment(folder,oldPath)
cd(folder)
path(oldPath)
end

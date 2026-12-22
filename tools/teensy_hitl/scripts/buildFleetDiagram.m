function buildFleetDiagram(mdl,source,rc,n,flexible,values)
% Build a new top level using only the input and UDP blocks of the template.
new_system(mdl);
% S-functions resolve port counts while wiring. Use ephemeral model variables.
mw=get_param(mdl,'ModelWorkspace');
for field=fieldnames(values)'
    name=field{1};
    if startsWith(name,'CL_') && ~strcmp(name,'CL_TrimResult')
        mw.assignin(name,values.(name));
    end
end
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete',...
    'FixedStep','0.002','SolverMode','SingleTasking','StopTime','CL_RT_StopTime',...
    'ReturnWorkspaceOutputs','on','SaveOutput','off','SaveTime','off',...
    'SignalLogging','off','EnablePacing','off','PacingRate','1',...
    'StopFcn','coflyRtHilStopSummary(bdroot);','Location',[40 60 1510 960]);
if rc,set_param(mdl,'EnablePacing','on');end
m=mdl;
type='多刚体';block='multibody';
if flexible,type='柔性';block='flexible';end
ids=char(65:64+n);
title='脚本指令';
if rc,title='遥控器输入';end
note(m,30,15,['CoFly    /    ' type ' ' num2str(n) ' 机      ·      ' title '      /      2 ms'],17)
note(m,30,65,'01    板端锁步与动力学',12)
note(m,1020,65,'02    每拍记录',12)
if rc
    makeRadio(m,source)
else
    add_block([source '/Script_Radio_Source'],[m '/Radio'],...
        'Position',[35 151 175 189],'BackgroundColor','lightBlue');
end
add_block('simulink/Discrete/Zero-Order Hold',[m '/Radio_at_2ms'],...
    'SampleTime','0.002','Position',[220 155 285 185])
connect(m,'Radio/1','Radio_at_2ms/1')
copy='UDP_transaction_at_2ms';
udp=[m '/' copy];
add_block([source '/' copy],udp,'Position',[405 100 600 196],'BackgroundColor','lightBlue','ContentPreviewEnabled','off');
codec='CoFly V2 encode and decode MEX';
params=get_param([udp '/' codec],'Parameters');
if n==3
    set_param([udp '/' codec],'Parameters',[params ', 1']);
    delete_line(udp,[codec '/7'],'Commit_pulse/1');
    delete_block([udp '/Commit_pulse']);
else
    resizeTransport(udp,codec,params,n)
end
for k=2:3
    out={'Out1','Commit','Transport_ms'};name=out{k};
    add_block('built-in/Outport',[udp '/' name],'Port',num2str(k),'Position',[890 350+k*60 920 364+k*60]);
    port=n+[5 4 6];connect(udp,sprintf('%s/%d',codec,port(k)),[name '/1']);
end
if flexible
    sfun='flexible_sfun';param='CL_Flexible_Case,CL_Flexible_Slope';
    if n~=3,param=[param ',CL_RT_Count'];end
    dim=180*n+12;
    tags={ids,'Step','Servo','Wing','Beam'};
    logs={'wireLog','diagLog','actuatorLog','wingLog','beamLog'};
else
    sfun='fleet_sfun';param='CL_Fleet,CL_RT_Count';
    dim=2*(5+n);
    tags={ids,'Step','State'};
    logs={'wireLog','diagLog','xLog'};
end
add_block('built-in/S-Function',[m '/' block],'FunctionName',sfun,...
    'Parameters',param,'Position',[851 100 973 224],...
    'BackgroundColor','[0.780, 0.930, 0.840]','AttributesFormatString',sprintf('%d states',dim));
from(m,ids,235,116,'feedback');
connect(m,'feedback/1',[copy '/1']);
connect(m,'Radio_at_2ms/1',[copy '/2']);
plantInput=addSurfaceModel(m,n,false,flexible);
connect(m,plantInput,[block '/1'],'Surface_rad_and_throttle');
connect(m,[copy '/2'],[block '/2']);
tag(m,[copy '/3'],'UDP',495,253);
tag(m,'Radio_at_2ms/1','RC',260,253);
tag(m,[copy '/1'],'PWM',595,294);
for k=1:numel(tags)
    tag(m,[block '/' num2str(k)],tags{k},982,110+25*(k-1))
end
logs=[logs {'transportLog','radioLog','pwmLog'}];
tags=[tags {'UDP','RC','PWM'}];
for k=1:numel(logs)
    x=1070+205*floor((k-1)/4); y=121+45*mod(k-1,4);
    name=logs{k};
    f=['log_' name];from(m,tags{k},x,y,f);
    add_block('built-in/ToWorkspace',[m '/' name],'VariableName',name,...
        'SaveFormat','Timeseries','MaxDataPoints','inf','ShowName','off',...
        'Position',[x+74 y-13 x+196 y+13]);
    connect(m,[f '/1'],[name '/1'])
end
w=7*n; a=4*n; wing=3*(4*n+1); beam=60*n;
note(m,30,315,['03    飞行状态与执行机构      ·      机号 ' ids '，从中心向外依次左右排列'],12)
panel(m,1,'Attitude','姿态角',{ids,ids,ids},[w w w],...
    {1:7:w,2:7:w,3:7:w},{'Roll','Pitch','Yaw'},{'deg','deg','deg'});
panel(m,2,'Body_rates','机体系角速度',{ids,ids,ids},[w w w],...
    {4:7:w,5:7:w,6:7:w},{'p','q','r'},{'deg/s','deg/s','deg/s'});
if flexible
    panel(m,3,'Air_and_thrust','空速与推力',{ids,'Servo'},[w a],...
        {7:7:w,3*n+1:a},{'Airspeed','Thrust'},{'m/s','N'});
    panel(m,4,'Surfaces','实际舵角',{'Servo','Servo','Servo'},[a a a],...
        {1:3:3*n,2:3:3*n,3:3:3*n},{'Left aileron','Elevator','Right aileron'},{'deg','deg','deg'});
    note(m,30,496,sprintf('04    柔性结构与计算耗时      ·      %d 个主翼节点从左至右编号，梁载荷按单元局部轴输出',4*n+1),12)
    panel(m,5,'Wing_deflection','主翼节点位移',{'Wing','Wing','Wing'},[wing wing wing],...
        {1:3:wing,2:3:wing,3:3:wing},{'Right','Forward','Up'},{'m','m','m'});
    panel(m,6,'Internal_force','主翼梁内力',{'Beam','Beam','Beam'},[beam beam beam],...
        {1:6:24*n,2:6:24*n,3:6:24*n},{'Fx','Fy','Fz'},{'N','N','N'});
    panel(m,7,'Internal_moment','主翼梁内力矩',{'Beam','Beam','Beam'},[beam beam beam],...
        {4:6:24*n,5:6:24*n,6:6:24*n},{'Mx','My','Mz'},{'N m','N m','N m'});
    panel(m,8,'Timing','迭代次数与耗时',{'Step','Step','UDP'},[3 3 1],...
        {3,2,1},{'Newton iterations','Plant update','UDP transaction'},{'count','ms','ms'});
    meter(m,3,'Thrust_N','Servo',a,3*n+1:a,'轴向推力  [N]')
    meter(m,4,'Steps_ms_iterations','Step',3,1:3,'步数 / 动力学 ms / 迭代次数')
else
    panel(m,3,'Air_and_throttle','空速与油门',{ids,'PWM'},[w 5*n],...
        {7:7:w,4:5:5*n},{'Airspeed','Throttle'},{'m/s','us'});
    panel(m,4,'Surfaces','舵面指令',{'PWM','PWM','PWM'},5*n*[1 1 1],...
        {1:5:5*n,3:5:5*n,2:5:5*n},{'Left aileron','Elevator','Right aileron'},{'us','us','us'});
    note(m,30,496,'04    中心机运动与计算耗时',12)
    panel(m,5,'Position','位置',{'State','State','State'},dim*[1 1 1],{1,2,3},{'North','East','Down'},{'m','m','m'});
    panel(m,6,'Velocity','机体系速度',{'State','State','State'},dim*[1 1 1],...
        {n+6,n+7,n+8},{'u','v','w'},{'m/s','m/s','m/s'});
    if n>1
        panel(m,7,'Hinges','铰链状态',{'State','State'},[dim dim],{7:n+5,n+12:dim},{'Roll','Rate'},{'rad','rad/s'});
    else
        panel(m,7,'Radio_channels','遥控器指令',{'RC'},8,{1:8},{'Radio'},{'normalized'});
    end
    panel(m,8,'Timing','计算耗时',{'Step','UDP'},[3 1],{2,1},{'Plant update','UDP transaction'},{'ms','ms'});
    meter(m,3,'Throttle_us','PWM',5*n,4:5:5*n,'油门指令 [us]')
    meter(m,4,'Steps_ms','Step',3,1:2,'步数 / 动力学 ms')
end
note(m,30,678,'05    运行读数      ·      姿态与空速为当前状态，耗时对应上一完成拍',12)
meter(m,1,'Roll_deg',ids,w,1:7:w,['滚转角 ' ids '  [deg]'])
meter(m,2,'Airspeed_mps',ids,w,7:7:w,['空速 ' ids '  [m/s]'])
end

function resizeTransport(udp,codec,params,n)
% Preserve the UDP library masks, the while iterator and all four inputs.
for block={codec,'Send_gate_ABC'}
    ph=get_param([udp '/' block{1}],'PortHandles');
    for p=reshape(ph.Outport,1,[])
        line=get_param(p,'Line');
        if line~=-1,delete_line(line);end
    end
end
for name={'Commit_pulse','Send_gate_ABC','UDP Send B loopback','UDP Send C loopback'}
    delete_block([udp '/' name{1}])
end
set_param([udp '/Wire_ABC_21'],'Name',sprintf('Wire_%d',7*n))
set_param([udp '/' codec],'Parameters',[params ', 1, ' num2str(n)],'Position',[145 88 325 262+24*n])
src=@(k)sprintf('%s/%d',codec,k);
if n>1
    add_block('built-in/Demux',[udp '/Send_gate'],'Outputs',num2str(n),'Position',[505 227 510 227+18*n])
    connect(udp,src(n+2),'Send_gate/1')
end
for k=1:n
    tx=sprintf('UDP Send %c loopback',64+k);
    if k>1
        y=120+110*(k-1);
        add_block([udp '/UDP Send A loopback'],[udp '/' tx],'Position',[670 y 855 y+60])
    end
    set_param([udp '/' tx '/UDP Send'],'remoteURL',sprintf('''127.0.0.%d''',1+k))
    connect(udp,src(k),[tx '/1'])
    connect(udp,src(n+1),[tx '/2'])
    gate=src(n+2);
    if n>1,gate=sprintf('Send_gate/%d',k);end
    connect(udp,gate,[tx '/Enable'])
end
connect(udp,src(n+3),'While Iterator/1')
connect(udp,src(n+5),'Out1/1')
set_param(udp,'ZoomFactor','FitSystem')
end

function makeRadio(m,source)
r=[m '/Radio'];
add_block('built-in/Subsystem',r,'ContentPreviewEnabled','off','Position',[35 151 175 189],'BackgroundColor','lightBlue');
for b={'Pilot_Joystick_All','Unused_Buttons','Unused_POV','RC_Joystick_Mapper','Disp_RC_Input_PWM_us'}
    add_block([source '/' b{1}],[r '/' b{1}])
end
for k=1:8
    opts={'AxisMap','AxisSign','AxisTrimUs','Deadzone','DefaultNorm','PwmRangeUs','AxisRawMin','AxisRawMax'};
    b=['RC_Const_' opts{k}];
    add_block([source '/' b],[r '/' b]);
    connect(r,[b '/1'],sprintf('RC_Joystick_Mapper/%d',k+1))
end
add_block('built-in/Outport',[r '/Command'],'Position',[-375 932 -345 946]);
connect(r,'Pilot_Joystick_All/1','RC_Joystick_Mapper/1')
connect(r,'Pilot_Joystick_All/2','Unused_Buttons/1')
connect(r,'Pilot_Joystick_All/3','Unused_POV/1')
connect(r,'RC_Joystick_Mapper/1','Command/1')
connect(r,'RC_Joystick_Mapper/2','Disp_RC_Input_PWM_us/1')
set_param(r,'ContentPreviewEnabled','off','ZoomFactor','FitSystem')
end

function panel(m,k,name,caption,tags,widths,indices,titles,units)
x=35+350*mod(k-1,4);y=360+181*floor((k-1)/4);
note(m,x,y,caption,10)
n=numel(tags);
blk=[m '/' name];
add_block('simulink/Sinks/Scope',blk,'NumInputPorts',num2str(n),...
    'OpenAtSimulationStart','off','Position',[x+225 y+26 x+302 y+26+n*32]);
sc=get_param(blk,'ScopeConfiguration');
sc.LayoutDimensions=[n 1];sc.AxesScaling='Auto';sc.Position=[90 70 1050 790];
for j=1:n
    sc.ActiveDisplay=j;sc.Title=titles{j};sc.YLabel=units{j};sc.ShowGrid=true;sc.ShowLegend=true;
    src=selectSignal(m,x,y+42+32*(j-1),tags{j},widths(j),indices{j},[name '_' num2str(j)]);
    connect(m,src,sprintf('%s/%d',name,j),strtok(titles{j}))
end
end

function meter(m,k,name,t,width,idx,caption)
x=35+350*(k-1);y=722;
note(m,x,y,caption,10)
src=selectSignal(m,x,y+62,t,width,idx,name);
add_block('simulink/Sinks/Display',[m '/' name],'Format','short','Decimation','100',...
    'Position',[x+175 y+27 x+302 y+max(97,35+17*numel(idx))],'ShowName','off');
connect(m,src,[name '/1'])
end

function src=selectSignal(m,x,y,t,width,idx,name)
f=['From_' name];from(m,t,x,y,f);
src=[f '/1'];
if ~isequal(idx,1:width)
    s=['Select_' name];
    add_block('simulink/Signal Routing/Selector',[m '/' s],...
        'NumberOfDimensions','1','IndexOptionArray',{'Index vector (dialog)'},...
        'IndexParamArray',{mat2str(idx)},'InputPortWidth',num2str(width),...
        'ShowName','off','Position',[x+100 y-12 x+146 y+12]);
    connect(m,src,[s '/1']);src=[s '/1'];
end
end

function tag(m,src,t,x,y)
name=['To_' t];
add_block('built-in/Goto',[m '/' name],'GotoTag',t,'TagVisibility','local',...
    'Position',[x y-10 x+72 y+10],'ShowName','off')
connect(m,src,[name '/1'])
end

function from(m,t,x,y,name)
add_block('built-in/From',[m '/' name],'GotoTag',t,'ShowName','off',...
    'Position',[x y-10 x+65 y+10]);
end

function note(m,x,y,label,sz)
a=Simulink.Annotation(m,label);a.Position=[x y];a.FontSize=sz;a.FontWeight='bold';
end

function connect(m,src,dst,label)
h=add_line(m,src,dst,'autorouting','on');
if nargin==4,set_param(h,'Name',label);end
end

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
title='脚本遥控输入';
if rc,title='遥控器输入';end
note(m,30,15,['CoFly    /    ' type ' ' num2str(n) ' 机      ·      ' title '      /      2 ms'],17)
note(m,35,55,'01    板端锁步与动力学',12)
note(m,1210,55,'02    每拍记录',12)
note(m,35,362,'03    飞控日志分析',12)
note(m,35,470,['04    飞行状态与执行机构     ·     ' ids '  从中心向外依次左右排列'],12)
note(m,35,948,'05    计算耗时与求解器',12)
addFlightAnalysis(m,n,false)
note(m,323,411,'运行结束后打开本次各机 Logger 文件     ·     保存布局、对齐时间、批量导出',11)
note(m,765,1040,'整拍耗时、通信与动力学分项、各阶段重试次数     ·     运行结束后查看',11)
if rc
    makeRadio(m,source)
else
    addRadioSequence(m,'Radio',[162 131 233 169])
end
add_block('simulink/Discrete/Zero-Order Hold',[m '/Radio_at_2ms'],...
    'SampleTime','0.002','Position',[252 135 292 165])
connect(m,'Radio/1','Radio_at_2ms/1')
tag(m,'Radio_at_2ms/1','RC',310,150)

copy='UDP_transaction_at_2ms';
udp=[m '/' copy];
add_block([source '/' copy],udp,'Position',[520 94 695 206],...
    'BackgroundColor','white','ContentPreviewEnabled','off');
wireTransport(udp,n)
inputs(m,copy,415,{ids,'RC'})
outputs(m,copy,725,{'PWM','Commit','UDP','Demand'})

% 映射和动力学只读自己的输入。所有监视分支通过本层标签取数。
addSurfaceModel(m,n,false,flexible);
inputs(m,'Surface_angles',35,{'Demand'})
outputs(m,'Surface_angles',310,{'Targets'})
if flexible
    sfun='flexible_sfun';param='CL_Flexible_Case,CL_RT_Count';
    dim=180*n+12;
    tags={ids,'Step','Servo','Wing','Beam'};
    logs={'wireLog','diagLog','actuatorLog','wingLog','beamLog'};
    plantInput='Targets';
    extra={};
else
    sfun='fleet_sfun';param='CL_Fleet,CL_RT_Count';
    dim=2*(5+n);
    tags={ids,'Step','State'};
    logs={'wireLog','diagLog','xLog'};
    plantInput='Actual';
    inputs(m,'Servo_dynamics',415,{'Targets'})
    outputs(m,'Servo_dynamics',725,{plantInput})
    extra={plantInput,'surfaceActualLog'};
end
add_block('built-in/S-Function',[m '/' block],'FunctionName',sfun,...
    'Parameters',param,'Position',[935 110 1065 280],...
    'AttributesFormatString',sprintf('%d states',dim));
inputs(m,block,830,{plantInput,'Commit'})
outputs(m,block,1095,tags)

logs=[logs {'transportLog','radioLog','pwmLog','surfaceInputLog'} extra(2:2:end)];
tags=[tags {'UDP','RC','PWM','Targets'} extra(1:2:end)];
for k=1:numel(logs)
    x=1210+270*floor((k-1)/5); y=117+43*mod(k-1,5);
    name=logs{k};
    f=['log_' name];from(m,tags{k},x,y,f);
    add_block('built-in/ToWorkspace',[m '/' name],'VariableName',name,...
        'SaveFormat','Timeseries','MaxDataPoints','inf','ShowName','off',...
        'Position',[x+95 y-14 x+245 y+14]);
    connect(m,[f '/1'],[name '/1'])
end
w=7*n; wing=3*(4*n+1); beam=60*n;
panel(m,1,'Attitude','姿态角',{ids,ids,ids},[w w w],...
    {1:7:w,2:7:w,3:7:w},{'Roll','Pitch','Yaw'},{'deg','deg','deg'});
panel(m,2,'Body_rates','机体系角速度',{ids,ids,ids},[w w w],...
    {4:7:w,5:7:w,6:7:w},{'p','q','r'},{'deg/s','deg/s','deg/s'});
panel(m,3,'Airspeed','空速',{ids},w,{7:7:w},{'Airspeed'},{'m/s'});
if flexible
    panel(m,5,'Wing_deflection','主翼节点位移',{'Wing','Wing','Wing'},[wing wing wing],...
        {1:3:wing,2:3:wing,3:3:wing},{'Right','Forward','Up'},{'m','m','m'});
    panel(m,6,'Internal_force','主翼梁内力',{'Beam','Beam','Beam'},[beam beam beam],...
        {1:6:24*n,2:6:24*n,3:6:24*n},{'Fx','Fy','Fz'},{'N','N','N'});
    panel(m,7,'Internal_moment','主翼梁内力矩',{'Beam','Beam','Beam'},[beam beam beam],...
        {4:6:24*n,5:6:24*n,6:6:24*n},{'Mx','My','Mz'},{'N m','N m','N m'});
    panel(m,8,'Timing','迭代次数与耗时',{'Step','Step','UDP'},[3 3 1],...
        {3,2,1},{'Newton iterations','Plant update','UDP transaction'},{'count','ms','ms'});
else
    panel(m,5,'Position','位置',{'State','State','State'},dim*[1 1 1],{1,2,3},{'North','East','Down'},{'m','m','m'});
    panel(m,6,'Velocity','机体系速度',{'State','State','State'},dim*[1 1 1],...
        {n+6,n+7,n+8},{'u','v','w'},{'m/s','m/s','m/s'});
    if n>1
        panel(m,7,'Hinges','铰链状态',{'State','State'},[dim dim],{7:n+5,n+12:dim},{'Roll','Rate'},{'rad','rad/s'});
    else
        panel(m,7,'Radio_channels','遥控器指令',{'RC'},8,{1:8},{'Radio'},{'normalized'});
    end
    panel(m,8,'Timing','计算耗时',{'Step','UDP'},[3 1],{2,1},{'Plant update','UDP transaction'},{'ms','ms'});
end
end

function wireTransport(udp,n)
% 保留模板的接收、编解码、迭代和发送块，按实际机数在本层重新接线。
codec='CoFly V2 encode and decode MEX';
wire='Wire_ABC_21';
gate='Send_gate_ABC';
radio='Radio_Cmd_8ch';
for block={codec,gate,'UDP Receive',wire,radio}
    ph=get_param([udp '/' block{1}],'PortHandles');
    for p=reshape(ph.Outport,1,[])
        line=get_param(p,'Line');
        if line~=-1,delete_line(line);end
    end
end
delete_block([udp '/Commit_pulse'])
params=[get_param([udp '/' codec],'Parameters') ', 1'];
if n~=3
    params=[params ', ' num2str(n)];
    set_param([udp '/' wire],'Name',sprintf('Wire_%d',7*n))
    wire=sprintf('Wire_%d',7*n);
    delete_block([udp '/UDP Send B loopback'])
    delete_block([udp '/UDP Send C loopback'])
    set_param([udp '/' gate],'Name','Send_gate')
    gate='Send_gate';
end
set_param([udp '/' codec],'Parameters',params,'Position',[320 75 534 75+52*(n+7)])
ports=get_param([udp '/' codec],'PortHandles');
src=@(k)sprintf('%s/%d',codec,k);
inY=@(k) portY(ports.Inport(k));
outY=@(k) portY(ports.Outport(k));
note(udp,55,24,'01    接收与输入',12)
note(udp,320,24,'02    锁步事务',12)
note(udp,930,24,'03    按机发送',12)
dy=(inY(2)-inY(1))/2;
set_param([udp '/UDP Receive'],'dims','1025','Position',[55 inY(1)-dy 218 inY(2)+dy])
connect(udp,'UDP Receive/1',[codec '/1'])
connect(udp,'UDP Receive/2',[codec '/2'])
set_param([udp '/' wire],'Position',[160 inY(3)-8 215 inY(3)+8])
set_param([udp '/' radio],'Position',[160 inY(4)-8 215 inY(4)+8])
connect(udp,[wire '/1'],[codec '/3'])
connect(udp,[radio '/1'],[codec '/4'])

% 共用一个包长，各机只取自己的字节和使能位。
tag(udp,src(n+1),'Length',580,outY(n+1))
if n>1
    y=outY(n+2);
    set_param([udp '/' gate],'Outputs',num2str(n),'ShowName','off',...
        'Position',[715 y-16*n 720 y+16*n])
    connect(udp,src(n+2),[gate '/1'])
    g=get_param([udp '/' gate],'PortHandles');
else
    delete_block([udp '/' gate])
end
for k=1:n
    id=char(64+k);
    tx=['UDP Send ' id ' loopback'];
    if n~=3 && k>1
        add_block([udp '/UDP Send A loopback'],[udp '/' tx])
    end
    y=105+160*(k-1);
    sender=[udp '/' tx];
    set_param(sender,'Position',[1050 y 1240 y+80],'ContentPreviewEnabled','off')
    set_param([sender '/UDP Send'],'remoteURL',sprintf('''127.0.0.%d''',1+k),...
        'Position',[260 90 430 210])
    set_param([sender '/Enable'],'Position',[330 25 360 55])
    set_param([sender '/Bytes'],'Position',[55 112 105 128])
    set_param([sender '/Length'],'Position',[55 172 105 188])
    set_param(sender,'ZoomFactor','FitSystem')
    bytes=['Bytes_' id]; enable=['Send_' id];
    tag(udp,src(k),bytes,580,outY(k))
    if n>1
        tag(udp,sprintf('%s/%d',gate,k),enable,762,portY(g.Outport(k)))
    else
        tag(udp,src(n+2),enable,580,outY(n+2))
    end
    inputs(udp,tx,930,{bytes,'Length'})
    from(udp,enable,930,y-24,enable)
    connect(udp,[enable '/1'],[tx '/Enable'])
end
y=outY(n+3);
set_param([udp '/While Iterator'],'Position',[580 y-18 667 y+18],'ShowName','off')
connect(udp,src(n+3),'While Iterator/1')
% 顶层端口 1~4 固定为 PWM、提交、耗时、归一化控制量。
set_param([udp '/Out1'],'Name','PWM_us')
names={'PWM_us','Commit','Transport_ms','Normalized_controls'};
indices=n+[5 4 6 7];
for k=1:4
    name=names{k};y=outY(indices(k));
    if k>1,add_block('built-in/Outport',[udp '/' name],'Port',num2str(k));end
    set_param([udp '/' name],'Position',[600 y-8 650 y+8])
    connect(udp,src(indices(k)),[name '/1'])
end
set_param(udp,'ZoomFactor','FitSystem')
end

function y=portY(port)
p=get_param(port,'Position'); y=p(2);
end

function inputs(m,block,x,tags)
ph=get_param([m '/' block],'PortHandles');
for k=1:numel(tags)
    name=sprintf('From_%s_%d',block,k);
    from(m,tags{k},x,portY(ph.Inport(k)),name)
    connect(m,[name '/1'],sprintf('%s/%d',block,k))
end
end

function outputs(m,block,x,tags)
ph=get_param([m '/' block],'PortHandles');
for k=1:numel(tags)
    tag(m,sprintf('%s/%d',block,k),tags{k},x,portY(ph.Outport(k)))
end
end

function makeRadio(m,source)
r=[m '/Radio'];
add_block('built-in/Subsystem',r,'ContentPreviewEnabled','off','Position',[35 131 175 169],'BackgroundColor','white');
for b={'Pilot_Joystick_All','Unused_Buttons','Unused_POV','RC_Joystick_Mapper','Disp_RC_Input_PWM_us'}
    add_block([source '/' b{1}],[r '/' b{1}])
end
set_param([r '/RC_Joystick_Mapper'],'Position',[545 30 875 570])
mapper=get_param([r '/RC_Joystick_Mapper'],'PortHandles');
y=portY(mapper.Inport(1));
set_param([r '/Pilot_Joystick_All'],'Position',[30 y-20 210 y+100])
set_param([r '/Unused_Buttons'],'Position',[260 y+34 272 y+46],'ShowName','off')
set_param([r '/Unused_POV'],'Position',[260 y+74 272 y+86],'ShowName','off')
opts={'AxisMap','AxisSign','AxisTrimUs','Deadzone','DefaultNorm','PwmRangeUs','AxisRawMin','AxisRawMax'};
for k=1:8
    b=['RC_Const_' opts{k}];
    y=portY(mapper.Inport(k+1));
    add_block([source '/' b],[r '/' b],'ShowName','off','Position',[305 y-16 475 y+16]);
    connect(r,[b '/1'],sprintf('RC_Joystick_Mapper/%d',k+1))
end
y=portY(mapper.Outport(1));
add_block('built-in/Outport',[r '/Command'],'Position',[940 y-8 990 y+8]);
y=portY(mapper.Outport(2));
set_param([r '/Disp_RC_Input_PWM_us'],'Position',[940 y-95 1110 y+95])
connect(r,'Pilot_Joystick_All/1','RC_Joystick_Mapper/1')
connect(r,'Pilot_Joystick_All/2','Unused_Buttons/1')
connect(r,'Pilot_Joystick_All/3','Unused_POV/1')
connect(r,'RC_Joystick_Mapper/1','Command/1')
connect(r,'RC_Joystick_Mapper/2','Disp_RC_Input_PWM_us/1')
set_param(r,'ContentPreviewEnabled','off','ZoomFactor','FitSystem')
end

function panel(m,k,name,caption,tags,widths,indices,titles,units)
x=35+430*mod(k-1,4); y=510; pitch=42;
if k>=5,y=730;end
if k==8,x=35;y=990;pitch=38;end
addScopePanel(m,x,y,pitch,name,caption,tags,widths,indices,titles,units)
end

function tag(m,src,t,x,y)
name=['To_' t];
add_block('built-in/Goto',[m '/' name],'GotoTag',t,'TagVisibility','local',...
    'Position',[x y-10 x+72 y+10],'ShowName','off')
connect(m,src,[name '/1'])
end

function from(m,t,x,y,name)
add_block('built-in/From',[m '/' name],'GotoTag',t,'ShowName','off',...
    'Position',[x y-10 x+72 y+10]);
end

function note(m,x,y,label,sz)
a=Simulink.Annotation(m,label);a.Position=[x y];a.FontSize=sz;a.FontWeight='bold';
end

function connect(m,src,dst,label)
h=add_line(m,src,dst,'autorouting','on');
if nargin==4,set_param(h,'Name',label);end
end

function buildHILModels()
% Build each supported plant for both command sources in a fresh directory.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'host','interfaces'),fullfile(root,'host','initialization'),...
    fullfile(root,'build'),'-begin')
n=coflyAircraftCount();
[~,~,folder]=coflyModelPath(root,'multibody','script',n);
templates=fullfile(root,'host','templates');
if ~isfolder(folder),mkdir(folder);end
work=fullfile(root,'_work');
if ~isfolder(work),mkdir(work);end
stage=tempname(work);mkdir(stage)
load_system('simulink')
plants={'multibody'};
if ismember(n,[3 5])
    plants{end+1}='flexible';
else
    fprintf('跳过 flexible 的模型生成，%d 机无完整数据，仍可运行 multibody。\n',n)
end
names={};
for plant=plants
    for mode={'script','rc_joystick'}
        names{end+1}=generate(root,templates,stage,plant{1},mode{1},n); %#ok<AGROW>
    end
end
names{end+1}=generate(root,templates,stage,'multibody','rc_test',n);
assert(n==coflyAircraftCount(),'构建过程中机数发生变化，请再次运行 buildHIL。')
info=struct('count',n,'release',version('-release'),'models',{names},'plants',{plants},'surfaceInput',3,'liveStation',1,'flexibleActuators',1);
save(fullfile(stage,'built.mat'),'info')
% Publish only after every generated model passes compilation.
if isfile(fullfile(folder,'built.mat'))
    movefile(fullfile(folder,'built.mat'),fullfile(stage,'previous.mat'));
end
for item=names
    file=[item{1} '.slx'];
    movefile(fullfile(stage,file),fullfile(folder,file),'f');
end
movefile(fullfile(stage,'built.mat'),fullfile(folder,'built.mat'))
fprintf('PASS %d 个模型  %s\n',numel(names),folder)
end

function mdl=generate(root,templates,stage,plant,mode,n)
rc=strcmp(mode,'rc_joystick');calibrate=strcmp(mode,'rc_test');
[~,mdl]=coflyModelPath(root,plant,mode,n);
assert(~bdIsLoaded(mdl),'CoFly:ModelOpen','请保存并关闭 %s 再构建。',mdl)
cfg=struct('Plant',plant,'ControlSource',mode,'Verbose',false,'AutoSaveLog',false);
v=coflyRtInitWorkspace(cfg,true);
target=fullfile(stage,[mdl '.slx']);
cleanup=onCleanup(@()closeBuildModel(mdl)); %#ok<NASGU>
if calibrate
    copyfile(fullfile(templates,'Test_RC_Joystick.slx'),target);
elseif n==3 && strcmp(plant,'multibody')
    % Preserve the original continuous 8DOF diagram and guidance subsystem.
    copyfile(fullfile(templates,[templateName(rc) '.slx']),target);
else
    source=templateName(rc);
    assert(~bdIsLoaded(source),'请先关闭模板 %s。',source)
    load_system(fullfile(templates,[source '.slx']))
    cleanupSource=onCleanup(@()closeBuildModel(source)); %#ok<NASGU>
    buildFleetDiagram(mdl,source,rc,n,strcmp(plant,'flexible'),v)
    mw=get_param(mdl,'ModelWorkspace');
    mw.clear()
    set_param(mdl,'ZoomFactor','FitSystem')
    save_system(mdl,target)
    close_system(mdl,0)
end
load_system(target)
% Compile with temporary model-local values. No build variables are exported
% to the user's base workspace or saved to the generated SLX.
mw=get_param(mdl,'ModelWorkspace');
if ~calibrate && n==3 && strcmp(plant,'multibody')
    % Refresh the template's cached port count before wiring normalized controls.
    codec=[mdl '/UDP_transaction_at_2ms/CoFly V2 encode and decode MEX'];
    args=get_param(codec,'Parameters');
    set_param(codec,'Parameters','0, 0, 0.002, 0')
    set_param([mdl '/UDP_transaction_at_2ms/UDP Receive'],'dims','1025')
    addSurfaceModel(mdl,n,true,false);
    addFlightAnalysis(mdl,n,true)
    if ~rc
        old=[mdl '/Script_Radio_Source'];
        ports=get_param(old,'PortHandles');
        line=get_param(ports.Outport,'Line');
        dst=get_param(line,'DstPortHandle');
        pos=get_param(old,'Position');
        delete_line(line);delete_block(old);
        addRadioSequence(mdl,'Script_Radio_Source',pos)
        ports=get_param(old,'PortHandles');
        for j=1:numel(dst),add_line(mdl,ports.Outport,dst(j),'autorouting','on');end
    end
    set_param(codec,'Parameters',args)
    save_system(mdl,target)
end
fields=fieldnames(v);
for i=1:numel(fields)
    name=fields{i};
    if ~strcmp(name,'CL_TrimResult'),mw.assignin(name,v.(name));end
end
if ~calibrate
    checkEndpoints(mdl)
    for block={'Flight_data_browser','Step_timing','ServoSetpoint'}
        assert(getSimulinkBlockHandle([mdl '/' block{1}])>0)
    end
    if n~=3 || strcmp(plant,'flexible')
        assert(numel(find_system(mdl,'SearchDepth',1,'BlockType','Scope'))==8)
    end
end
set_param(mdl,'SimulationCommand','update')
assert(isempty(Simulink.BlockDiagram.getAlgebraicLoops(mdl)),'CoFly:Loop','%s 存在代数环',mdl)
fprintf('PASS %s\n',mdl)
end

function name=templateName(rc)
name='multibody_template';
if rc,name=[name '_RC'];end
end

function closeBuildModel(mdl)
if bdIsLoaded(mdl),close_system(mdl,0);end
end

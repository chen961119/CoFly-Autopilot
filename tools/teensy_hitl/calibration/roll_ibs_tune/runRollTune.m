function runRollTune(tags,scenarios,useStock,work)
% Three native nodes in an isolated SIL directory. Leave the default build untouched.
root=fileparts(which('runFlightTuningSil'));
if nargin<4,work=fullfile(root,'runs','roll_ibs_tune_work');end
if nargin<3,useStock=false;end
oldpath=path;onExit=onCleanup(@()path(oldpath));
keys={'IBS_K1','IBS_K2','IBS_ACC','IBS_TIME','IBS_JERK','IBS_TWO','COFLY_SIL_IBS','COFLY_RUN'};
prev=cellfun(@getenv,keys,'UniformOutput',false);
restore=onCleanup(@()restoreEnv(keys,prev));
for sc=scenarios
    runCase(root,work,tags,char(sc),keys,useStock)
end
end

function runCase(root,work,names,scenario,keys,useStock)
addpath(fullfile(root,'host','initialization'),fullfile(root,'host','interfaces'));
assert(coflyAircraftCount()==3 && ~bdIsLoaded('CoFly_flexible_3_RT'));

cfg=struct('Plant','flexible','ControlSource','script','TargetEndpoint','sil', ...
    'ScenarioMode',scenario,'StopTime_s',12,'VirtualParamImport',true, ...
    'OpenModel',false,'Verbose',false,'EnableRealTimePacing','off');
switch scenario
    case 'screen'
        cfg.CustomScenario=[0 0 3 .25 0;1 6 3 .25 0;3 -6 3 .25 0;5 0 3 .25 0;8 0 3 .25 0];
    case 'low'
        cfg.CustomScenario=[0 0 3 .17 0;2 5 3 .17 0;5 -5 3 .17 0;8 0 3 .17 0;14 0 3 .17 0];
    case 'challenge'
        cfg.CustomScenario=[0 0 3 .28 0;2 8 4 .32 0;5 -8 4 .32 0;8 0 3 .28 0;11 0 6 .37 0;14 0 3 .30 0;18 0 3 .30 0];
    case 'high'
        cfg.CustomScenario=[0 0 3 .25 0;6 0 3 .32 0;12 0 3 .42 0;16 0 3 .35 0;18 5 3 .35 0;21 -5 3 .35 0;24 0 3 .35 0;30 0 3 .35 0];
    otherwise,error('Unknown scenario')
end
cfg.StopTime_s=cfg.CustomScenario(end,1);
cfg.ScenarioMode='custom';
for j=1:numel(names)
    name=char(names(j));
    src=fullfile(work,'profiles',name);
    label=name;
    if useStock,label=[name '_stock'];end
    folder=fullfile(work,scenario,label);
    assert(~isfile(fullfile(folder,'complete.txt')));
    if ~isfolder(folder),mkdir(folder);end
    setenv('COFLY_RUN',folder);
    x=sscanf(fileread(fullfile(src,'test.txt')),'%f');
    assert(numel(x)==8)
    for k=1:6
        ii=[1 2 3 4 5 8];
        setenv(keys{k},num2str(x(ii(k)),12));
    end
    setenv('COFLY_SIL_IBS',sprintf('%.9g,%.9g,0',x(6:7)));
    [params,files]=coflyReadFlightParams(src,3);
    if useStock
        % A stock DLL ignores the trial TD and feedback settings. Do not
        % silently label a k2=24 run with an archived profile's k2=6.
        if params.A.roll_controller==2
            g=params.A.ibs_roll_increment_gain;
            assert(all(abs(x(:)'-[.5 24 6 .14 130 g g 0])<1e-6), ...
                'Stock IBS uses k2=24 and a uniform gain. Use trial nodes for archived gains.')
        end
        setenv('COFLY_SIL_IBS','');
    end
    [vars,model]=coflyRtInitWorkspace(cfg);
    if j==1,cleanup=onCleanup(@() close_system(model,0));end
    if ~useStock
        addpath(fullfile(work,'host','interfaces'),'-begin')
        assert(startsWith(which('coflyLoopback'),work))
    else
        assert(~startsWith(which('coflyLoopback'),work))
    end
    assert(isequal(size(vars.CL_RT_VirtualFiles,2),3));
    fprintf('BEGIN %s %s %s\n',scenario,label,string(datetime('now')))
    writematrix(cfg.CustomScenario,fullfile(folder,'command.csv'))
    in=Simulink.SimulationInput(model);
    in=in.setVariable('CL_RT_FlightParams',params);
    in=in.setVariable('CL_RT_VirtualFiles',files);
    assignin('base','CL_RT_FlightParams',params);
    assignin('base','CL_RT_VirtualFiles',files);
    out=sim(in);
    tr=evalin('base','CoFlyLockstepTrace');
    n=double(tr.Completed);
    assert(isempty(tr.Failure) && n==round(cfg.StopTime_s/.002) && tr.PlantSteps==n && tr.VirtualParamMask==7 && tr.Aborted==7);
    get=@(key) squeeze(tr.FlightLog(strcmp(tr.FlightLogColumns,key),:,:)).';
    roll=params.A.roll_controller; pitch=params.A.pitch_controller;
    a=get('rollIbsControlOutput.selected'); b=get('segmentedRollControlOutput.selected');
    assert(all(a(:,1)==(roll==2)) && all(b(:,1)==(roll==1)));
    valid=get('rollIbsControlOutput.valid');
    if roll==2,assert(all(valid(:,1)));end
    if roll==1,valid=get('segmentedRollControlOutput.valid');assert(all(valid(:,1)));end
    active=get('activePitchController');
    assert(all(active(3:end,:)==pitch,'all'));
    phi=rad2deg(get('equivalentRollControlOutput.equivalentRollAngle'));phi=phi(:,1);
    ref=rad2deg(get('targets.roll'));ref=ref(:,1);
    thetaRef=rad2deg(get('targets.pitch'));thetaRef=thetaRef(:,1);
    t=(0:numel(phi)-1)'/50;
    wire=squeeze(out.wireLog.Data);
    if size(wire,2)~=21,wire=wire.';end
    wire=wire(1:n,:);
    assert(all(isfinite(wire),'all'));
    theta=wire(:,[2 9 16]); p=wire(:,[4 11 18]); q=wire(:,[5 12 19]); air=wire(:,7);
    opp=(p(:,2)-p(:,3))/4;
    ti=(0:n-1)'*.002;
    margin=inf(n,5);
    for id=1:3
        board=params.(char(64+id));
        for ch=[1 2 3 5]
            pwm=double(reshape(tr.PwmUs(ch,id,1:n),[],1));
            margin(:,ch)=min(margin(:,ch),min(pwm-board.(sprintf('pwm_servo%d_min_us',ch)), ...
                board.(sprintf('pwm_servo%d_max_us',ch))-pwm));
        end
    end
    ail=min(margin(:,1:2),[],2);ele=margin(:,3);rud=margin(:,5);
    rollRmse=sqrt(mean((phi-ref).^2)); rollPeak=max(abs(phi));
    pitchErr=theta(1:10:end,:)-thetaRef;
    use=t>=1;
    pitchRmse=sqrt(mean(pitchErr(use,:).^2,'all'));
    pitchPeak=max(abs(pitchErr(use,:)),[],'all');
    tail=ti>=ti(end)-1.999;
    oppStd=std(opp(tail),1); oppPeak=max(abs(opp)); pStd=max(std(p(tail,:),1)); qStd=max(std(q(tail,:),1));
    qPeak=max(abs(q),[],'all'); finalRoll=mean(phi(end-24:end)); finalPitch=max(abs(mean(pitchErr(end-24:end,:),1)));
    satA=nnz(ail<=0);satE=nnz(ele<=0);satR=nnz(rud<=0); minA=min(ail);minE=min(ele);
    vMin=min(air);vMax=max(air);
    label=string(name); session=tr.Session;
    result=table(label,roll,pitch,rollRmse,rollPeak,pitchRmse,pitchPeak,oppStd,oppPeak,pStd,qStd,qPeak,finalRoll,finalPitch,satA,satE,satR,minA,minE,vMin,vMax,session);
    writetable(result,fullfile(folder,'metrics.csv'));
    writetable(table(t,ref,phi,thetaRef),fullfile(folder,'tracking.csv'));
    writetable(table(ti,theta,p,q,air,opp,ail,ele,rud),fullfile(folder,'response.csv'));
    surface=squeeze(out.actuatorLog.Data);
    if size(surface,2)~=12,surface=surface.';end
    de=surface(1:n,[2 5 8])-surface(1,[2 5 8]);
    us=double(squeeze(tr.PwmUs(3,:,1:n))).';
    speeds=wire(:,[7 14 21]);
    writetable(table(ti,de,us,speeds),fullfile(folder,'elevator.csv'));

    da=surface(1:n,[1 3 4 6 7 9])-surface(1,[1 3 4 6 7 9]);
    pwmA=double(reshape(tr.PwmUs(1:2,1:3,1:n),6,n)).';
    bank=wire(:,[1 8 15]);
    writetable(table(ti,da,pwmA,bank),fullfile(folder,'aileron.csv'));
    if roll==1
        segRef=rad2deg([get('segmentedRollControlOutput.rateTarget[0]'), ...
                        get('segmentedRollControlOutput.rateTarget[1]')]);
        segRate=rad2deg([get('segmentedRollControlOutput.rateMean[0]'), ...
                         get('segmentedRollControlOutput.rateMean[1]')]);
        segOut=[get('segmentedRollControlOutput.pidOutputs[0]'), ...
                get('segmentedRollControlOutput.pidOutputs[1]')];
        if ~isempty(segRef) && ~isempty(segRate) && ~isempty(segOut)
            % Segment calculations are on A. The three columns of each get() are A/B/C.
            segRef=segRef(:,[1 4]); segRate=segRate(:,[1 4]); segOut=segOut(:,[1 4]);
            writetable(table(t,segRef,segRate,segOut),fullfile(folder,'segments.csv'));
        end
    end
    if roll==2
        data=table(t);
        for key=["angleMean","angleRef","rateMean","rateRef","acceleration","accelerationRef","increment","deflectionRad","estimatedRad"]
            for idx=0:1+ismember(key,["deflectionRad","estimatedRad"])
                a=get(sprintf('rollIbsControlOutput.%s[%d]',key,idx));
                data.(sprintf('%s%d',key,idx))=rad2deg(a(:,1));
            end
        end
        writetable(data,fullfile(folder,'ibs.csv'));
    end
    if pitch==1
        source=@(key) get(['pitchIndiControlOutput.' key]);
        validIndi=source('isValid');
        assert(all(validIndi(3:end,:)==1,'all'));
        qref=rad2deg(source('q_ref'));qf=rad2deg(source('q_f'));
        qdref=rad2deg(source('q_dot_ref'));qdmeas=rad2deg(source('q_dot_meas'));
        cmdE=rad2deg(source('delta_e_cmd'));hatE=rad2deg(source('delta_e_hat'));
        writetable(table(t,qref,qf,qdref,qdmeas,cmdE,hatE,validIndi),fullfile(folder,'indi.csv'));
    end
    fprintf('Measured speed range [m/s] %.6f - %.6f\n',min(speeds,[],'all'),max(speeds,[],'all'));

    assert(min(speeds,[],'all')>=10-1e-5 && max(speeds,[],'all')<=20)
    f=fopen(fullfile(folder,'complete.txt'),'w');fprintf(f,'%.9g ',x);fclose(f);
    disp(result);
    fprintf('DONE %s %s %s\n',scenario,label,string(datetime('now')))
end
end

function restoreEnv(keys,prev)
for i=1:numel(keys),setenv(keys{i},prev{i});end
end

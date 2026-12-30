function results=runFlightTuningSil(names,scenario,work,speed20DropTime)
% Replays normalized three-board parameter sets from calibration/tuning.py.
arguments
    names (1,:) string
    scenario (1,:) char {mustBeMember(scenario,{'train','extended','roll_step','pitch_step','challenge','speed','speed20','roll20','plateau','near','pitchOnly','pitchHigh','indiTune'})}='train'
    work (1,:) char = ''
    speed20DropTime (1,1) double {mustBeGreaterThan(speed20DropTime,12),mustBeLessThan(speed20DropTime,30)} = 16.96
end
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'host','initialization'),fullfile(root,'host','interfaces'));
assert(coflyAircraftCount()==3 && ~bdIsLoaded('CoFly_flexible_3_RT'));
if isempty(work),work=fullfile(root,'runs','tuning_1223');end
parent=getenv('COFLY_RUN');
oldTrial=getenv('COFLY_SIL_IBS');
restoreRun=onCleanup(@()setenv('COFLY_RUN',parent));
restoreTrial=onCleanup(@()setenv('COFLY_SIL_IBS',oldTrial));
cfg=struct('Plant','flexible','ControlSource','script','TargetEndpoint','sil', ...
    'ScenarioMode',scenario,'StopTime_s',12,'VirtualParamImport',true, ...
    'OpenModel',false,'Verbose',false,'EnableRealTimePacing','off');
switch scenario
    case 'indiTune'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=26;
        cfg.CustomScenario=[0 0 3 .25 0;4 0 5 .25 0;6 0 5 .32 0;7 0 3 .32 0;...
            12 0 3 .42 0;16 0 3 .35 0;18 0 5 .35 0;21 0 3 .35 0;26 0 3 .35 0];
    case 'pitchOnly'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=18;
        cfg.CustomScenario=[0 0 3 .30 0;6 0 5 .30 0;10 0 3 .30 0;18 0 3 .30 0];
    case 'pitchHigh'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=32;
        cfg.CustomScenario=[0 0 3 .25 0;6 0 3 .32 0;12 0 3 .42 0;16 0 3 .35 0;...
            20 0 5 .35 0;24 0 3 .35 0;32 0 3 .35 0];
    case 'train'
        cfg.ScenarioMode='custom';
        cfg.CustomScenario=[0 0 3 .30 0;1 5 3 .30 0;2.4 5 5 .30 0;4 -5 5 .30 0;6 -5 3 .30 0;7 0 3 .30 0];
    case 'challenge'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=18;
        cfg.CustomScenario=[0 0 3 .28 0;2 8 4 .32 0;5 -8 4 .32 0;8 0 3 .28 0;11 0 6 .37 0;14 0 3 .30 0];
    case 'speed'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=42;
        cfg.CustomScenario=[0 0 3 .25 0;6 0 3 .32 0;12 0 3 .42 0;18 0 3 .52 0;24 0 3 .6 0;30 0 3 .24 0;42 0 3 .24 0];
    case 'speed20'
        % Open-loop approach and dwell below 20 m/s for the three-board B comparison.
        % The model sees only throttle commands. Check all three airspeeds after SIL.
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=42;
        cfg.CustomScenario=[0 0 3 .25 0;6 0 3 .32 0;12 0 3 .42 0; ...
            speed20DropTime 0 3 .36 0;30 0 3 .24 0;42 0 3 .24 0];
    case 'roll20'
        % Opposite roll steps near the speed ceiling, with room for transient airspeed.
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=30;
        cfg.CustomScenario=[0 0 3 .25 0;6 0 3 .32 0;12 0 3 .42 0;16 0 3 .35 0; ...
            18 5 3 .35 0;21 -5 3 .35 0;24 0 3 .35 0;30 0 3 .35 0];
    case 'near'
        % Dwell near the November flight speeds using identical throttle commands.
        % Use measured V for the analysis. The airspeed loop stays disabled.
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=34;
        cfg.CustomScenario=[0 0 3 .32 0;5.1 0 3 .234 0;15 0 3 .337 0; ...
            18 0 3 .28 0;25 0 3 .372 0;27.5 0 3 .323 0;34 0 3 .323 0];
    case 'plateau'
        cfg.ScenarioMode='custom';
        cfg.StopTime_s=30;
        cfg.CustomScenario=[0 0 3 .44 0;14 0 3.8 .44 0;15 0 3 .44 0;30 0 3 .44 0];
    case 'extended'
        cfg.StopTime_s=26;
    case 'pitch_step'
        cfg.StopTime_s=24;
end
results=table();
for j=1:numel(names)
    name=char(names(j));
    src=fullfile(work,'profiles',name);
    folder=fullfile(work,scenario,name);
    if ~isfolder(folder),mkdir(folder);end
    setenv('COFLY_RUN',folder);
    setenv('COFLY_SIL_IBS','');
    spec=fullfile(src,'ibs.txt');
    if isfile(spec),setenv('COFLY_SIL_IBS',strtrim(fileread(spec)));end
    [params,files]=coflyReadFlightParams(src,3);
    [vars,model]=coflyRtInitWorkspace(cfg);
    if j==1,cleanup=onCleanup(@() close_system(model,0));end
    assert(isequal(size(vars.CL_RT_VirtualFiles,2),3));
    assert(all([params.A.maxRoll params.A.maxPitch params.A.Trim_pitch_angle]==[80 60 3]));
    assignin('base','CL_RT_FlightParams',params);
    assignin('base','CL_RT_VirtualFiles',files);
    fprintf('Trial %s %s\n',scenario,name)
    in=Simulink.SimulationInput(model);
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
    if roll==1
        % Flexible plant order per board is left, elevator, right. Keep all six channels.
        da=surface(1:n,[1 3 4 6 7 9])-surface(1,[1 3 4 6 7 9]);
        pwmA=double(reshape(tr.PwmUs(1:2,1:3,1:n),6,n)).';
        writetable(table(ti,da,pwmA),fullfile(folder,'aileron.csv'));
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
    if pitch==1
        source=@(key) get(['pitchIndiControlOutput.' key]);
        validIndi=source('isValid');
        assert(all(validIndi(3:end,:)==1,'all'));
        qref=rad2deg(source('q_ref'));qf=rad2deg(source('q_f'));
        qdref=rad2deg(source('q_dot_ref'));qdmeas=rad2deg(source('q_dot_meas'));
        cmdE=rad2deg(source('delta_e_cmd'));hatE=rad2deg(source('delta_e_hat'));
        writetable(table(t,qref,qf,qdref,qdmeas,cmdE,hatE,validIndi),fullfile(folder,'indi.csv'));
    end
    if any(strcmp(scenario,{'speed20','roll20','pitchOnly','pitchHigh','indiTune'}))
        peak=max(speeds,[],1);
        fprintf('Peak airspeeds A/B/C [m/s]: %.5f %.5f %.5f\n',peak);
        assert(all(peak<=20),'speed20:limit','Measured airspeed exceeded 20 m/s.');
    end
    disp(result);
    results=[results;result]; %#ok<AGROW>
end
end

function results = runRollIbsSil(modes, duration, scenario, sweep)
%RUNROLLIBSSIL Compare three roll controllers in the 3-aircraft flexible SIL.
% From tools/teensy_hitl after buildHIL, in a separate MATLAB session:
%   results = runRollIbsSil();
%   extended = runRollIbsSil([0 2],26,'extended');
%   runRollIbsSil([0 2],12,'roll_step',true) compares gains with/without damping.
arguments
    modes (1,:) double {mustBeNonempty,mustBeMember(modes,[0 1 2])} = [0 1 2]
    duration (1,1) double {mustBeFinite,mustBeGreaterThanOrEqual(duration,12)} = 12
    scenario (1,:) char {mustBeMember(scenario,{'roll_step','extended'})} = 'roll_step'
    sweep (1,1) logical = false
end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'host','initialization'),fullfile(root,'host','interfaces'));
assert(coflyAircraftCount()==3,'Select the three-aircraft build.');
cfg = struct('Plant','flexible','ControlSource','script','TargetEndpoint','sil', ...
    'ScenarioMode',scenario,'StopTime_s',duration,'VirtualParamImport',true, ...
    'OpenModel',false,'Verbose',false,'EnableRealTimePacing','off');
extended = strcmp(scenario,'extended');
assert(~extended || duration>=26,'Use at least 26 seconds for the extended scenario.');
results = table();
curves = struct([]);
folder = fullfile(root,'runs');
savedRun = getenv('COFLY_RUN');
savedTrial = getenv('COFLY_SIL_IBS');
restoreRun = onCleanup(@() setenv('COFLY_RUN',savedRun));
restoreTrial = onCleanup(@() setenv('COFLY_SIL_IBS',savedTrial));
if sweep
    assert(isequal(modes,[0 2]),'Use [0 2] for the paired IBS sweep.');
    folder = fullfile(folder,['ibs_calibrated_' scenario '_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
    mkdir(folder);
    setenv('COFLY_RUN',folder);
    % Same three gains, first without then with the local differential term.
    modes = [0 2 2 2 2 2 2];
    trials = [NaN NaN 1; 1 1 0; .6 .6 0; .6 .1 0; 1 1 1; .6 .6 1; .6 .1 1];
    fprintf('Sweep folder %s\n',folder);
end
assert(~bdIsLoaded('CoFly_flexible_3_RT'),'Run in a session without an open flexible 3-aircraft model.');
for j = 1:numel(modes)
    mode = modes(j);
    setenv('COFLY_SIL_IBS','');
    if sweep && mode==2
        setenv('COFLY_SIL_IBS',sprintf('%.8g,%.8g,%d',trials(j,:)));
    end
    [vars, model] = coflyRtInitWorkspace(cfg);
    if isempty(curves)
        closeModel = onCleanup(@() close_system(model,0));
    end
    % Change only the RAM copy, including the CRC used by firmware validation.
    params = vars.CL_RT_FlightParams;
    files = vars.CL_RT_VirtualFiles;
    body = char(nonzeros(files(:,1)).');
    body = regexprep(body,'CRC32=[0-9a-fA-F]{8}\n$','');
    assert(params.A.flight_mode==1 && params.A.configurationControlScale==0 && params.A.configurationAngle==0);
    body = regexprep(body,'roll_controller:int=\d+',sprintf('roll_controller:int=%d',mode));
    crc = java.util.zip.CRC32();
    crc.update(typecast(uint8(body),'int8'));
    payload = uint8([body sprintf('CRC32=%08x\n',crc.getValue())]);
    files(:,1) = 0;
    files(1:numel(payload),1) = payload;
    params.A.roll_controller = mode;
    assignin('base','CL_RT_FlightParams',params);
    assignin('base','CL_RT_VirtualFiles',files);
    fprintf('Starting three-aircraft SIL mode %d %s\n', mode,getenv('COFLY_SIL_IBS'));
    in = Simulink.SimulationInput(model);
    out = sim(in);
    trace = evalin('base','CoFlyLockstepTrace');
    assert(isempty(trace.Failure) && trace.Completed==round(duration/0.002) && ...
        trace.PlantSteps==trace.Completed && trace.VirtualParamMask==7 && trace.Aborted==7);
    get = @(name) reshape(trace.FlightLog(strcmp(trace.FlightLogColumns,name),1,:),[],1);
    t = (0:size(trace.FlightLog,3)-1)'/50;
    phi = rad2deg(get('equivalentRollControlOutput.equivalentRollAngle'));
    target = rad2deg(get('targets.roll'));
    assert(all(isfinite(phi)) && any(target>3) && any(target< -3));
    assert(all(get('rollIbsControlOutput.selected')==(mode==2)));
    assert(all(get('segmentedRollControlOutput.selected')==(mode==1)));
    if mode==2
        assert(all(get('rollIbsControlOutput.valid')));
        assert(any(abs(get('rollIbsControlOutput.increment[0]'))>1e-4));
    end
    if extended
        events = [1 6 9 14];
    else
        events = [1 4 7];
    end
    pos = mean(phi(t>=events(2)-0.5 & t<events(2)));
    neg = mean(phi(t>=events(end)-0.5 & t<events(end)));
    tail = mean(phi(t>=duration-0.5));
    peak = max(abs(phi));
    rmse = sqrt(mean((phi-target).^2));
    t90 = responseTimes(t,phi,target,events);

    % The whole-aircraft mean can hide opposite motion of BA and AC.
    % Use every 2 ms plant sample, including transients, before decimation.
    n = double(trace.Completed);
    wire = samples(out.wireLog,21,n);
    p = wire(:,[4 11 18]); % A, B, C in deg/s
    segmentRate = (p(:,1)+p(:,2:3))/2;
    differential = (segmentRate(:,1)-segmentRate(:,2))/2;
    tailRate = max(std(segmentRate(end-999:end,:),1));
    diffPeak = max(abs(differential));
    diffTail = std(differential(end-999:end),1);
    [aileron, elevator, rudder] = pwmMargins(trace.PwmUs,params,n);
    limitSteps = nnz(aileron<=0);
    elevatorSteps = nnz(elevator<=0);
    rudderSteps = nnz(rudder<=0);
    marginUs = min(aileron);
    % The flexible plant reports absolute [left, elevator, right] per aircraft.
    servo = samples(out.actuatorLog,12,n);
    delta = servo(:,[1 3 4 6 7 9])-servo(1,[1 3 4 6 7 9]);
    minAilDeg = min(delta,[],'all');
    maxAilDeg = max(delta,[],'all');
    row = table(mode,pos,neg,tail,peak,rmse,t90,tailRate,diffPeak,diffTail, ...
        limitSteps,elevatorSteps,rudderSteps,marginUs,minAilDeg,maxAilDeg);
    if sweep
        assert(isequal([params.A.k_Clp,params.B.k_Clp,params.C.k_Clp],[.018 .018 .018]));
        row.session = double(trace.Session);
        row.kCommon = trials(j,1);
        row.kOpposing = trials(j,2);
        row.localDamping = trials(j,3);
        damping = squeeze(trace.FlightLog(strcmp(trace.FlightLogColumns,'rollDampingControlOutput.dampingCommand'),:,:));
        row.dampingPeak = max(abs(damping),[],2).';
        assert(numel(row.dampingPeak)==3 && all((row.dampingPeak>0)==logical(row.localDamping)), ...
            'Damping trace does not match the trial on all three boards.');
        row.diffRms = sqrt(mean(differential.^2));
        row.tailHz = peakFrequency(differential(end-999:end));
        row.actualPairDiffDeg = max(abs(delta(:,1:2:end)-delta(:,2:2:end)),[],1);
        row.pidDifference = 0;
        if j>1
            assert(isequal(target,curves(1).target));
            row.pidDifference = sqrt(mean((phi-curves(1).phi).^2));
        end
        fast = (0:n-1)'*.002;
        writetable(table(fast,p,differential,aileron,elevator,rudder,delta), ...
            fullfile(folder,sprintf('motion_%u.csv',trace.Session)));
    end
    results = [results; row]; %#ok<AGROW>
    disp(results(end,:))
    curves(end+1).mode = mode; %#ok<AGROW>
    curves(end).phi = phi;
    curves(end).target = target;
    curves(end).differential = differential;
    curves(end).margin = aileron;
    if sweep
        % Log failed performance cases too. Never relax the regular IBS regression.
        writetable(results,fullfile(folder,'summary.csv'));
        traces = table(t,target);
        traces.phi = [curves.phi];
        writetable(traces,fullfile(folder,'roll_traces.csv'));
    elseif mode==2
        assert(pos>3 && neg< -3 && peak<8 && abs(tail)<0.5,'IBS tracking or return failed.');
        assert(all(isfinite(t90)) && tailRate<1,'Check IBS response or residual wing oscillation.');
        assert(limitSteps+elevatorSteps+rudderSteps==0,'Check IBS surface saturation.');
    end
end
if sweep
    plotIbsTrials(folder,t,target,curves,results)
    return
end
baseline = find(modes==0,1);
if ~isempty(baseline)
    results.pidDifference = arrayfun(@(c) sqrt(mean((c.phi-curves(baseline).phi).^2)),curves).';
end
prefix = fullfile(root,'runs',sprintf('roll_ibs_%s_%u',scenario,trace.Session));
writetable(results,[prefix '.csv']);
plotRoll(prefix,t,target,curves)
fprintf('Roll SIL summary %s\n', prefix)
end

function hz = peakFrequency(x)
n = numel(x);
w = .5-.5*cos(2*pi*(0:n-1)'/(n-1));
power = abs(fft(w.*(x-mean(x))));
[~,idx] = max(power(2:n/2+1));
hz = idx*500/n;
end

function plotIbsTrials(folder,t,target,curves,results)
fig = figure('Visible','off','Color','w','Position',[0 0 1210 920]);
cleanup = onCleanup(@() close(fig));
tl = tiledlayout(fig,3,2,'Padding','compact','TileSpacing','compact');
names = {'Equivalent PID','Raw 1 / 1','Uniform 0.6 / 0.6','Split 0.6 / 0.1'};
colors = [.18 .23 .30; .79 .24 .09; .57 .34 .70; .00 .46 .55];
fast = (0:numel(curves(1).margin)-1)'*.002;
for side=1:2
    ids = [1 (2:4)+3*(side-1)];
    for panel=1:3
        ax=nexttile(tl,2*(panel-1)+side);
        hold(ax,'on')
        if panel==1
            stairs(t,target,'k:','DisplayName','RC','LineWidth',1.2)
        end
        for k=1:4
            c=curves(ids(k));
            if panel==1
                x=t; y=c.phi; ylabel('Roll (deg)')
            elseif panel==2
                x=fast; y=c.differential; ylabel('Opposing rate (deg/s)')
                set(ax,'YScale','log')
                y=sqrt(movmean(y.^2,100))+1e-8;
            else
                x=fast; y=c.margin; ylabel('Min PWM margin (us)')
            end
            plot(x,y,'Color',colors(k,:),'DisplayName',names{k},'LineWidth',1.1)
        end
        xlim([0 fast(end)+.002])
        grid on
        if panel==1
            title(sprintf('IBS local damping %d',results.localDamping(ids(2))))
            if side==1
                lg=legend(ax,'Orientation','horizontal');
                lg.Layout.Tile='south';
            end
        elseif panel==2
            title('Opposing roll rate, 0.2 s moving RMS')
        else
            xlabel('Time (s)')
            ylim([0 inf])
        end
    end
end
exportgraphics(fig,fullfile(folder,'comparison.png'),'Resolution',130)
end

function times = responseTimes(t,phi,target,events)
% First 90% crossing from the pre-step angle to the settled RC setpoint.
times = nan(size(events));
for j = 1:numel(events)
    k = find(t>=events(j),1);
    window = t>=events(j) & t<events(j)+3;
    progress = (phi(window)-phi(k-1))/(target(k+100)-phi(k-1));
    crossed = find(progress>=0.9,1);
    if ~isempty(crossed)
        times(j) = t(k+crossed-1)-events(j);
    end
end
end

function values = samples(log,width,n)
values = squeeze(log.Data);
if size(values,2)~=width
    values = values.';
end
assert(size(values,2)==width && size(values,1)>=n);
values = values(1:n,:);
assert(all(isfinite(values),'all'));
end

function [aileron,elevator,rudder] = pwmMargins(pwm,params,n)
% Minimum signed distance to either configured endpoint at every tick.
margin = inf(n,5);
for id = 1:3
    p = params.(char(64+id));
    for ch = [1 2 3 5]
        u = double(reshape(pwm(ch,id,1:n),[],1));
        lo = p.(sprintf('pwm_servo%d_min_us',ch));
        hi = p.(sprintf('pwm_servo%d_max_us',ch));
        margin(:,ch) = min(margin(:,ch),min(u-lo,hi-u));
    end
end
aileron = min(margin(:,1:2),[],2);
elevator = margin(:,3);
rudder = margin(:,5);
end

function plotRoll(prefix,t,target,curves)
fig = figure('Visible','off','Color','w','Position',[0 0 1120 1000]);
cleanup = onCleanup(@() close(fig));
gridLayout = tiledlayout(fig,4,1,'Padding','compact','TileSpacing','compact');
names = {'Equivalent PID','Segmented PID','IBS'};
colors = [0.80 0.33 0.06; 0.56 0.57 0.64; 0.00 0.38 0.58];
fastTime = (0:numel(curves(1).margin)-1)'*0.002;
baseline = find([curves.mode]==0,1);
if isempty(baseline)
    reference = target;
    relativeTitle = 'Roll relative to RC target';
else
    reference = curves(baseline).phi;
    relativeTitle = 'Roll relative to equivalent PID';
end
titles = {'Three-aircraft flexible SIL   |   Whole-aircraft roll',relativeTitle, ...
    'Opposing motion   |   (p_{BA} - p_{AC}) / 2', ...
    'Six ailerons   |   Smallest distance to a PWM limit'};
labels = {'Roll (deg)','Difference (deg)','Rate (deg/s)','Margin (\mus)'};
for panel = 1:4
    ax = nexttile(gridLayout);
    hold(ax,'on')
    if panel==1
        stairs(t,target,'k--','LineWidth',1.25,'DisplayName','RC target')
    end
    for c = curves
        i = c.mode+1;
        switch panel
            case 1
                x = t;
                y = c.phi;
            case 2
                x = t;
                y = c.phi-reference;
            case 3
                x = fastTime;
                y = c.differential;
            case 4
                x = fastTime;
                y = c.margin;
        end
        plot(x,y,'Color',colors(i,:),'LineWidth',1.25,'DisplayName',names{i})
    end
    title(titles{panel})
    ylabel(labels{panel})
    grid on
    xlim([0 fastTime(end)+0.002])
    if panel==1
        legend('Location','northeast','Orientation','horizontal')
    end
end
xlabel('Time (s)')
yline(0,'k--')
ylim([0 inf])
exportgraphics(fig,[prefix '.png'],'Resolution',135);
end

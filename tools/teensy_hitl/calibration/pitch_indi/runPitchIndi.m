function runPitchIndi(work,scenarios,names)
% Run the same set of three boards for each parameter set. SIL only.
root=fileparts(which('runFlightTuningSil'));
if nargin<1,work=fullfile(root,'runs','pitch_indi_work');end
if nargin<2,scenarios="indiTune";end
if nargin<3,names=["pid","g17","q45","q55","filter4","g15","start"];end
addpath(fullfile(root,'host','initialization'));
for tag=names
    cfg=coflyReadFlightParams(fullfile(work,'profiles',tag),3);
    for b='ABC'
        a=cfg.(b);
        assert(a.roll_controller==1 && a.pitch_controller==(tag~="pid") && a.flight_mode==1 && a.airspeed_control_enabled==0);
        assert(isequal([a.Kp_roll_angle a.Ki_roll_angle a.B_loop_roll a.B_loop_pitch],[7.5 0 1 1]));
        assert(max(abs([a.Kp_roll_rate a.Ki_roll_rate a.Kd_roll_rate a.Kff_roll_rate]-[.18 .035 .0002 .1375]))<1e-7);
        ff=.5729578;if b=='C',ff=.5;end
        assert(max(abs([a.Kp_pitch_angle a.Ki_pitch_angle a.Kp_pitch_rate a.Ki_pitch_rate a.Kd_pitch_rate a.Kff_pitch_rate]-[5 0 .2 .3 0 ff]))<1e-7);
        if tag~="pid",assert(abs(a.indi_pitch_servo_delay_s-.01)<1e-7);end
    end
end
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    tbl=runFlightTuningSil(names,char(sc),work,16.40);
    assert(height(tbl)==numel(names) && all(tbl.roll==1));
    for k=1:numel(names)
        folder=fullfile(work,sc,names(k));
        v=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
        assert(max(v(:,8:10),[],'all')<=20);
        tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
        if k==1,cmd=tr(:,[1 2 4]);else,assert(isequal(cmd,tr(:,[1 2 4])));end
        assert(isfile(fullfile(folder,'aileron.csv')) && isfile(fullfile(folder,'segments.csv')));
        assert(names(k)=="pid" || isfile(fullfile(folder,'indi.csv')));
    end
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end

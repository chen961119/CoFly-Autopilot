function runRollInner75(work,scenarios)
% Compare exactly two rate controllers with the same three-board pitch and roll angle loops.
root=fileparts(which('runFlightTuningSil'));
if nargin<1,work=fullfile(root,'runs','roll_inner75_work');end
if nargin<2,scenarios=["train","roll20","challenge","extended","speed20"];end
addpath(fullfile(root,'host','initialization'));
names=["original","rate"];
for k=1:2
    cfg=coflyReadFlightParams(fullfile(work,'profiles',names(k)),3);
    for b='ABC'
        a=cfg.(b);
        gain=[.17188734 .11459156 .0002 .13750987;.18 .035 .0002 .1375];
        assert(a.roll_controller==1 && a.pitch_controller==0 && a.flight_mode==1 && a.airspeed_control_enabled==0);
        assert(isequal([a.Kp_roll_angle a.Ki_roll_angle a.B_loop_roll a.B_loop_pitch],[7.5 0 1 1]));
        assert(max(abs([a.Kp_roll_rate a.Ki_roll_rate a.Kd_roll_rate a.Kff_roll_rate]-gain(k,:)))<1e-7);
        ff=.5729578;if b=='C',ff=.5;end
        assert(max(abs([a.Kp_pitch_angle a.Ki_pitch_angle a.Kp_pitch_rate a.Ki_pitch_rate a.Kd_pitch_rate a.Kff_pitch_rate]-[5 0 .2 .3 0 ff]))<1e-7);
    end
end
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    tbl=runFlightTuningSil(names,char(sc),work,16.40);
    assert(height(tbl)==2 && all(tbl.roll==1) && all(tbl.pitch==0));
    for k=1:2
        folder=fullfile(work,sc,names(k));
        v=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
        assert(max(v(:,8:10),[],'all')<=20);
        tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
        if k==1,cmd=tr(:,[1 2 4]);else,assert(isequal(cmd,tr(:,[1 2 4])));end
        assert(isfile(fullfile(folder,'aileron.csv')) && isfile(fullfile(folder,'segments.csv')));
    end
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end

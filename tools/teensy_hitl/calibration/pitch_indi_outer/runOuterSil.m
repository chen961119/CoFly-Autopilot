function runOuterSil(work,scenarios)
% Compare two builds of the same three-node flight code with identical virtual files.
root=fileparts(which('runFlightTuningSil'));
if nargin<1,work=fullfile(root,'runs','pitch_indi_outer_work');end
if nargin<2,scenarios=["pitchHigh","speed20","pitchOnly","indiTune","challenge","roll20"];end
addpath(fullfile(root,'host','initialization'));
nodes=fullfile(root,'build','sil','n3');
for tag=["pid","p3","p5"]
    d=fullfile(work,'profiles',tag);
    pars=coflyReadFlightParams(d,3);
    for b='ABC'
        a=pars.(b);
        assert(a.roll_controller==1 && a.pitch_controller==(tag~="pid") && a.airspeed_control_enabled==0);
        assert(max(abs([a.Kp_roll_angle a.Ki_roll_angle a.B_loop_roll a.Kp_roll_rate a.Ki_roll_rate a.Kd_roll_rate a.Kff_roll_rate]-[7.5 0 1 .18 .035 .0002 .1375]))<1e-6);
        assert(max(abs([a.Kp_pitch_angle a.Ki_pitch_angle a.Kp_pitch_rate a.Ki_pitch_rate a.Kd_pitch_rate a.B_loop_pitch]-[5 0 .2 .3 0 1]))<1e-6)
        if tag~="pid"
            assert(isequal(fileread(fullfile(d,b,'params.cfg')),fileread(fullfile(work,'profiles','p3',b,'params.cfg'))))
            assert(max(abs([a.indi_pitch_q_gain a.indi_pitch_effectiveness a.indi_pitch_cmd_lpf_fc_hz a.indi_pitch_servo_delay_s a.indi_pitch_servo_tau_s]-[35 -275.768 4 .01 .015]))<1e-5);
        end
    end
end
finish=onCleanup(@() installNodes(work,nodes,'p5'));
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    installNodes(work,nodes,'p3');
    runFlightTuningSil(["pid","p3"],char(sc),work,16.40);
    installNodes(work,nodes,'p5');
    runFlightTuningSil("p5",char(sc),work,16.40);
    for tag=["pid","p3","p5"]
        folder=fullfile(work,sc,tag);
        el=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
        assert(max(el(:,8:10),[],'all')<=20);
        tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
        if tag=="pid",cmd=tr(:,[1 2 4]);else,assert(isequal(cmd,tr(:,[1 2 4])));end
        if tag~="pid"
            info=readmatrix(fullfile(folder,'indi.csv'),'NumHeaderLines',1);
            assert(all(info(3:end,20:22)==1,'all'));
            if tag=="p3",q0=info(1,2:4);else,assert(max(abs(info(1,2:4)./q0-5/3))<1e-5);end
        end
    end
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end
function installNodes(work,nodes,tag)
for b=1:3
    file=sprintf('node_%d.dll',b);
    src=fullfile(work,'build',tag,file);dest=fullfile(nodes,file);
    if ~isequal(bytes(src),bytes(dest))
        copyfile(src,dest);
        assert(isequal(bytes(src),bytes(dest)))
    end
end
fprintf('Verified binary for %s on A B C\n',tag);
end
function v=bytes(path)
f=fopen(path,'rb');assert(f>0);clean=onCleanup(@() fclose(f));v=fread(f,Inf,'*uint8');
end

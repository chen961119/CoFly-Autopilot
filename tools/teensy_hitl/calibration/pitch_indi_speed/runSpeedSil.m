function runSpeedSil(work,scenarios)
% Compare two builds of the same three-node flight code with identical virtual files.
root=fileparts(which('runFlightTuningSil'));
if nargin<1,work=fullfile(root,'runs','pitch_indi_10_20_work');end
if nargin<2,scenarios=["lowPair", "hold20", "slow", "highStep", "challenge", "roll20"];end
addpath(fullfile(root,'host','initialization'));
nodes=fullfile(root,'build','sil','n3');
for tag=["fixed","dynamic"]
    d=fullfile(work,'profiles',tag);
    pars=coflyReadFlightParams(d,3);
    for b='ABC'
        a=pars.(b);
        assert(a.roll_controller==1 && a.pitch_controller==1 && a.airspeed_control_enabled==0);
        assert(max(abs([a.Kp_roll_angle a.Ki_roll_angle a.B_loop_roll a.Kp_roll_rate a.Ki_roll_rate a.Kd_roll_rate a.Kff_roll_rate]-[7.5 0 1 .18 .035 .0002 .1375]))<1e-6);
        assert(max(abs([a.Kp_pitch_angle a.Ki_pitch_angle a.Kp_pitch_rate a.Ki_pitch_rate a.Kd_pitch_rate a.B_loop_pitch]-[5 0 .2 .3 0 1]))<1e-6)
        if tag=="dynamic"
            assert(isequal(fileread(fullfile(d,b,'params.cfg')),fileread(fullfile(work,'profiles','fixed',b,'params.cfg'))))
            assert(max(abs([a.indi_pitch_q_gain a.indi_pitch_effectiveness a.indi_pitch_cmd_lpf_fc_hz a.indi_pitch_servo_delay_s a.indi_pitch_servo_tau_s]-[35 -275.768 4 .01 .015]))<1e-5);
        end
    end
end
finish=onCleanup(@() installNodes(work,nodes,'current'));
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    for tag=["fixed","dynamic"]
        installNodes(work,nodes,tag);
        runSpeedTrial(tag,char(sc),work);
        folder=fullfile(work,sc,tag);
        tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
        if tag=="fixed",cmd=tr(:,[1 2 4]);else,assert(isequal(cmd,tr(:,[1 2 4])));end
        info=readmatrix(fullfile(folder,'indi.csv'),'NumHeaderLines',1);
        assert(all(info(3:end,20:22)==1,'all'));
        for b=1:3
            file=sprintf('air_%d.bin',b);
            src=fullfile(work,'build',tag,file);
            copyfile(src,fullfile(folder,file));
            f=fopen(src,'rb');assert(f>0);
            data=fread(f,[10 Inf],'*single')';fclose(f);
            assert(size(data,1)==10*size(tr,1) && all(isfinite(data),'all'));
            assert(all(data(:,2)>=10 & data(:,2)<=20));
            G=-275.768;
            if tag=="dynamic",G=G.*(double(data(:,2))/15).^2;end
            assert(max(abs(double(data(:,3))-G))<.001);
            fprintf('Air trace %d   n=%d   G=[%.4f %.4f]\n',b,size(data,1),min(data(:,3)),max(data(:,3)));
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

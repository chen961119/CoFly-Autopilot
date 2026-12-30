function chosen=screenIbsSpeed()
% Search from the strongest to the weakest remaining common-mode settings.
% This is a stress-test screen, not a stability or airworthiness criterion.
root=fileparts(mfilename('fullpath'));
chosen="";
for name=["mix_g32","mix_g25","mix_g20","mix_g15","mix_g12"]
    trial=runFlightTuningSil(name,'speed');
    file=fullfile(root,'runs','tuning_1223','speed',name,'response.csv');
    trace=readmatrix(file);
    % 500 Hz. Cover acceleration, top speed and the deceleration after 30 s.
    windows=reshape(trace(6001:19000,5:10),500,[],6);
    worst=max(std(windows,1,1),[],'all');
    fprintf('Speed check %s, largest single-board 1 s p/q std %.4f deg/s\n',name,worst);
    if trial.satA==0 && trial.satE==0 && worst<2
        chosen=name;
        break
    end
end
assert(strlength(chosen)>0,'No gain passed the high-speed screen.');
for scenario={'train','extended','challenge'}
    runFlightTuningSil(chosen,scenario{1});
end
end

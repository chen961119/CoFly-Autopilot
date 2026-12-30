function runRollB20(work,scenarios)
% Start from tools/teensy_hitl, using the dedicated profile and output directory.
if nargin<1,work=fullfile(fileparts(which('runFlightTuningSil')),'runs','roll_fixed_work','sil');end
if nargin<2,scenarios=["challenge","train","extended","speed20","roll20"];end
names=["pid7_b1","pid7_r1","pid9_b1","pid9_r1"];
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    tab=runFlightTuningSil(names,char(sc),work,16.40);
    assert(height(tab)==4 && all(tab.roll==1) && all(tab.pitch==0));
    for i=1:4
        folder=fullfile(work,sc,names(i));
        speed=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
        assert(max(speed(:,8:10),[],'all')<=20);
        assert(isfile(fullfile(folder,'aileron.csv')) && isfile(fullfile(folder,'segments.csv')));
    end
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end

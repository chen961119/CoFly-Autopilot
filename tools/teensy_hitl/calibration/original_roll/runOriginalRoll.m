function runOriginalRoll(work,scenarios)
% From tools/teensy_hitl. Run one independent three-board SIL per scenario.
if nargin<1,work=fullfile(fileparts(which('runFlightTuningSil')),'runs','original_roll_work');end
if nargin<2,scenarios=["train","roll20","challenge","extended","speed20"];end
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    tbl=runFlightTuningSil("original",char(sc),work,16.40);
    assert(height(tbl)==1 && tbl.roll==1 && tbl.pitch==0);
    folder=fullfile(work,sc,"original");
    v=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
    assert(max(v(:,8:10),[],'all')<=20);
    assert(isfile(fullfile(folder,'aileron.csv')) && isfile(fullfile(folder,'segments.csv')));
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end

function runPitchCompare(work,scenarios)
% Use an independent SIL directory with prepared virtual parameter files.
if nargin<1,work=fullfile(fileparts(which('runFlightTuningSil')),'runs','pitch_compare_work');end
if nargin<2,scenarios=["pitchOnly","pitchHigh","challenge","speed20"];end
for sc=scenarios
    fprintf('Begin %s %s\n',sc,string(datetime('now')));
    tbl=runFlightTuningSil(["current","pitch7","pitch9"],char(sc),work,16.40);
    assert(height(tbl)==3 && all(tbl.roll==1) && all(tbl.pitch==0));
    for k=1:height(tbl)
        v=readmatrix(fullfile(work,sc,tbl.label(k),'elevator.csv'),'NumHeaderLines',1);
        assert(max(v(:,8:10),[],'all')<=20);
    end
    fprintf('Completed %s %s\n',sc,string(datetime('now')));
end
end

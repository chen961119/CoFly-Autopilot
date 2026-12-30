function runPitchBPair(scenarios)
% Run sequentially. Each profile gets a separate three-node lockstep session.
% The current comparison is limited to 20 m/s. The older 'speed' scenario
% remains available by explicit name to reproduce the archived experiment.
if nargin==0, scenarios=["speed20","challenge","train","extended"]; end
here=pwd;
restore=onCleanup(@() cd(here));
cd(fileparts(which('runFlightTuningSil')));
names=["pid7_b01","pid7_b1","pid9_b01","pid9_b1"];
for scenario=scenarios
    fprintf('Beginning %s %s\n',scenario,string(datetime('now')));
    tab=runFlightTuningSil(names,char(scenario));
    assert(height(tab)==4 && all(tab.roll==1) && all(tab.pitch==0));
    fprintf('Completed %s %s\n',scenario,string(datetime('now')));
end
end

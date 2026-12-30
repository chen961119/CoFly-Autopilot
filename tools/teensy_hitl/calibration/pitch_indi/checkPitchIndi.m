function checkPitchIndi(work)
% Additional one-change comparisons from the initial INDI configuration.
if nargin<1,work=fullfile(fileparts(which('runFlightTuningSil')),'runs','pitch_indi_work');end
runPitchIndi(work,"indiTune",["checkG","checkK"]);
end

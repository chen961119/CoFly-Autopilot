function validatePitchIndi(work)
if nargin<1,work=fullfile(fileparts(which('runFlightTuningSil')),'runs','pitch_indi_work');end
runPitchIndi(work,["pitchOnly","pitchHigh","speed20","challenge","roll20"],["pid","filter4"]);
end

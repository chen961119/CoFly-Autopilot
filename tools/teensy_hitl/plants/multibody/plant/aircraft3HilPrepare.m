function [a,in] = aircraft3HilPrepare(mode,step_s)
% Prepare the original dynamics and the flat cooperative trim used on the bench.
cfg = aircraft3_init_defaults();
cfg.Mode = mode;
cfg.StepSize_s = step_s;
a = aircraft3_prepare(cfg);
if nargout<2,return;end
model = 'Aircraft3_HIL_Plant';
root = fileparts(mfilename('fullpath'));
file = fullfile(root,'models',[model '.slx']);
if bdIsLoaded(model)
    assert(strcmpi(get_param(model,'FileName'),file), ...
        'Aircraft3HIL:ModelPath','Close the other copy of %s.',model);
else
    load_system(file);
end
vars = aircraft3_block_parameters(a,a.x0);
in = Simulink.SimulationInput(model);
for name = string(fieldnames(vars)).'
    in = setVariable(in,name,vars.(name),Workspace=model);
end
in = setModelParameter(in,FixedStep=num2str(cfg.StepSize_s,16), ...
    StopTime=num2str(cfg.StopTime_s,16));
end

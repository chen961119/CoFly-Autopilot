function A3 = aircraft3_prepare(cfg)
%AIRCRAFT3_PREPARE 内部入口。按工况求配平。
cfg.Mode = validatestring(cfg.Mode,{'natural_anhedral','flat_outer','flat_cooperative'});
seed = modeSeed(cfg.Mode);
if isempty(cfg.JointGuess_deg)
    cfg.JointGuess_deg = seed.Joint_deg;
end
validateOptions(cfg);

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'init'),fullfile(root,'trim'), ...
    fullfile(root,'vendor','multibody_matlab'));
requireMex(fileparts(fileparts(fileparts(root))),'multibody_mex');

clock = tic;
[A3.Vehicle,A3.P,xSeed] = aircraft3_init_vehicle(cfg,seed);
[A3.Aero,A3.Prop,A3.Environment] = aircraft3_init_aeroprop(A3.Vehicle);
if ~cfg.EnableJointCY
    A3.Aero.CYeta = zeros(size(A3.Aero.CYeta));
end
if min(cfg.TrimAirspeed_mps,cfg.TrimAirspeed_mps+cfg.SpeedPerturb_mps)<=A3.Aero.MinSpeed
    error('Aircraft3:InitAirspeed','配平及起始仿真空速均须高于低速保护门槛。');
end
A3.DynamicsInput = A3.Vehicle.Case;
A3.Input.externalWrench = zeros(18,1);
A3.Config = cfg;
A3.Numerics = struct('StopTime',cfg.StopTime_s,'StepSize',cfg.StepSize_s);
A3.Meta = struct('BodyOrder','A_center_B_left_C_right', ...
    'CorrectionReference','flat_zero_alpha_beta_surfaces');
A3.Timing.ParameterSetup_s = toc(clock);
A3 = aircraft3_trim(A3,cfg,seed,xSeed);

end

function seed = modeSeed(mode)
% 初猜源自敲定版的三组工作点，每次仍调用配平求解器。
switch mode
    case 'natural_anhedral'
        angles = [0.938950064283212; -0.0139257085732877; -0.0288626935923031; 0.219759602879511];
        seed.Joint_deg = [-10.4100904878239; 10.4397990523671];
        seed.Aileron_deg = zeros(0,1);
        seed.Thrust_N = [0.755179849837206; 0.754676494680062; 0.755683204994350];
    case 'flat_outer'
        angles = [0.436097126818840; -0.484804269592130; -0.206500701796931; 0.0390590836596921];
        seed.Joint_deg = [0;0];
        seed.Aileron_deg = [2.89001717910029; 2.88913415962196];
        seed.Thrust_N = [0.788821728989266; 0.815546312803717; 0.762097145174815];
    case 'flat_cooperative'
        angles = [0.477109100226249; -0.675074867889312; -0.283162556186825; 0.0715762224923132];
        seed.Joint_deg = [0;0];
        seed.Aileron_deg = [2.87235100382013; 2.86287131345627; -0.252747078306144; -0.249077035655582];
        seed.Thrust_N = [0.786697829709960; 0.824658034722372; 0.748737624697549];
end
seed.Alpha_deg = angles(1);
seed.Beta_deg = angles(2);
seed.Bank_deg = angles(3);
seed.Elevator_deg = angles(4);
end

function validateOptions(cfg)
validateattributes(cfg.EnableJointCY,{'logical'},{'scalar'});
validateattributes(cfg.TrimAirspeed_mps,{'double'},{'real','finite','scalar','positive'});
validateattributes(cfg.PositionNED_m,{'double'},{'real','finite','size',[3 1]});
validateattributes(cfg.JointGuess_deg,{'double'},{'real','finite','size',[2 1]});
if ~isempty(cfg.JointFixed_deg)
    validateattributes(cfg.JointFixed_deg,{'double'},{'real','finite','size',[2 1]});
end
validateattributes(cfg.JointPerturb_deg,{'double'},{'real','finite','size',[2 1]});
validateattributes(cfg.Heading_deg,{'double'},{'real','finite','scalar'});
validateattributes(cfg.SpeedPerturb_mps,{'double'},{'real','finite','scalar'});
validateattributes(cfg.StopTime_s,{'double'},{'real','finite','scalar','positive'});
validateattributes(cfg.StepSize_s,{'double'},{'real','finite','scalar','positive'});
end

function requireMex(root,name)
expected = fullfile(root,'build',[name '.' mexext]);
if ~strcmpi(which(name),expected)
    error('Aircraft3:MexPath','%s 必须从本包的 build 目录加载。预期路径为 %s。',name,expected);
end
end

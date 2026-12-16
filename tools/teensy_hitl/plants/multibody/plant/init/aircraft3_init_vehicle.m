function [Vehicle,P,xSeed] = aircraft3_init_vehicle(cfg,seed)
%AIRCRAFT3_INIT_VEHICLE 装配三机单滚转拓扑和配平初猜。
% A 为中机，B 为左机，C 为右机。惯量和力臂均按各自 FRD 机体系。
Case.N = int32(3);
Case.parent = int32([0;1;1]); % 0
Case.side = int32([0;1;2]); % 中 左 右
Case.mode = int32([0;1;1]); % 单滚转
Case.mass = [1;1;1];                                             % kg
singleInertia = [0.02818 0 -3e-5;
                 0 0.016 0;
                 -3e-5 0 0.04414];    % kg·m²
Case.inertia = repmat(singleInertia,1,1,3);
Case.r_parent = [0 0 0;
                 0 -0.75 0.75;
                 0 0 0];                    % 父机质心到铰链，m
Case.r_child = [0 0 0;
                0 -0.75 0.75;
                0 0 0];                     % 铰链到子机质心，m
% 潜在轴顺序为 AB 滚转、AB 俯仰、AC 滚转、AC 俯仰。
Case.k_full = [3;0;3;0];                                         % N·m/rad
Case.eta0_full = zeros(4,1);                                      % 弹簧零力矩角，rad
Case.gNED = [0;0;9.8];                                           % m/s²

Vehicle.S_m2 = 0.315;
Vehicle.Span_m = 1.5;
Vehicle.Chord_m = 0.21;
Vehicle.BodyOrder = ["A","B","C"];

% 初猜与弹簧零位分别设置。平飞俯仰由速度和滚转计算。
angle = deg2rad(cfg.JointGuess_deg);
if ~isempty(cfg.JointFixed_deg)
    angle = deg2rad(cfg.JointFixed_deg);
end
alpha = deg2rad(seed.Alpha_deg);
beta = deg2rad(seed.Beta_deg);
bank = deg2rad(seed.Bank_deg);
v = cfg.TrimAirspeed_mps*[cos(beta)*cos(alpha); sin(beta); cos(beta)*sin(alpha)];
pitch = atan2(sin(bank)*v(2)+cos(bank)*v(3),v(1));
Case.initial_position_NED = cfg.PositionNED_m;
Case.initial_euler = [bank; pitch; deg2rad(cfg.Heading_deg)];
Case.initial_body_velocity = v;
Case.initial_body_rate = zeros(3,1);
Case.initial_angles_full = [angle(1);0;angle(2);0];
Case.initial_rates_full = zeros(4,1);

Vehicle.Case = Case;
[P,xSeed] = multibody_prepare_model(Case);
end

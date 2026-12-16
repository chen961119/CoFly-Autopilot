function A3 = aircraft3_trim(A3,cfg,seed,xSeed)
%AIRCRAFT3_TRIM 求解平飞，再为三架机分别定基线性推进。
startTrim = tic;
if exist('fsolve','file')~=2 || exist('fmincon','file')~=2 || exist('lsqnonlin','file')~=2
    error('Aircraft3:OptimizationToolbox','重新配平需要 Optimization Toolbox。');
end
isNatural = strcmp(cfg.Mode,'natural_anhedral');
isCooperative = strcmp(cfg.Mode,'flat_cooperative');
freeJoint = isNatural && isempty(cfg.JointFixed_deg);
fixedJoint = zeros(2,1);
if ~isempty(cfg.JointFixed_deg)
    fixedJoint = deg2rad(cfg.JointFixed_deg);
end

% 六个公共未知量为迎角、侧滑、滚转、共用升降舵、总推力基准和翼端差动。
guessT = seed.Thrust_N*(cfg.TrimAirspeed_mps/10)^2;
z0 = [deg2rad([seed.Alpha_deg;seed.Beta_deg;seed.Bank_deg;seed.Elevator_deg]); ...
    guessT(1);(guessT(2)-guessT(3))/2];
if freeJoint
    z0 = [z0; xSeed(7:8)];
elseif ~isNatural
    z0 = [z0; deg2rad(seed.Aileron_deg)];
end

h = multibody_mex('init',A3.P);
releaseCore = onCleanup(@()multibody_mex('free',h)); %#ok<NASGU>
res = @(z)evaluate(z,A3,h,cfg,xSeed,freeJoint,fixedJoint,isNatural,isCooperative);
if isCooperative
    limit = A3.Aero.MaxAbsSurface;
    [lo,hi] = commonBounds(A3);
    lo = [lo;repmat(-limit,4,1)];
    hi = [hi;repmat(limit,4,1)];
    opts = optimoptions('fmincon','Display','off','Algorithm','sqp', ...
        'ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10, ...
        'StepTolerance',1e-13,'MaxFunctionEvaluations',1500);
    [z,~,flag] = fmincon(@(v)sum(v(7:10).^2),z0,[],[],[],[],lo,hi,@(v)constraints(res,v),opts);
elseif isNatural && ~freeJoint
    % 两个关节角固定且无副翼时是过定约束。最小二乘用于诊断，
    % 最后仍按与其它模式相同的全残差门槛验收。
    [lo,hi] = commonBounds(A3);
    opts = optimoptions('lsqnonlin','Display','off','FunctionTolerance',1e-14, ...
        'OptimalityTolerance',1e-12,'StepTolerance',1e-13);
    [z,~,~,flag] = lsqnonlin(res,z0,lo,hi,opts);
else
    opts = optimoptions('fsolve','Display','off','FunctionTolerance',1e-12, ...
        'OptimalityTolerance',1e-12,'StepTolerance',1e-13,'MaxFunctionEvaluations',1000);
    [z,~,flag] = fsolve(res,z0,opts);
end
[r,xTrim,surface,T,FTrim,dTrim,dx] = res(z);
if flag<=0 || max(abs(r))>=1e-7 || abs(dx(3))>=1e-8 || max(abs(dx(4:8)))>=1e-9
    error('Aircraft3:TrimResidual', ...
        '%s 配平失败，关节角 %s deg，残差 max|dx(9:16)|=%.6g，dD/dt=%.6g m/s，exitflag=%d。', ...
        cfg.Mode,mat2str(rad2deg(xTrim(7:8)).',6),max(abs(r)),dx(3),flag);
end
if ~all(T>0) || ~all(dTrim.Valid)
    error('Aircraft3:TrimOutOfRange','%s 的推力或气动量超出配平验收范围。',cfg.Mode);
end
if freeJoint && ~(xTrim(7)<0 && xTrim(8)>0)
    error('Aircraft3:TrimGeometry','自然下反求解未得到 B 左侧、C 右侧均向下的构型。');
end
trimTime = toc(startTrim);

startProp = tic;
[lin,prop] = fitPropulsion(A3.Prop,dTrim.AirVelocityBody(1,:).',T);
propTime = toc(startProp);
A3.xTrim = xTrim;
A3.x0 = xTrim;
A3.x0(7:8) = xTrim(7:8)+deg2rad(cfg.JointPerturb_deg);
A3.x0(9:11) = xTrim(9:11)*((cfg.TrimAirspeed_mps+cfg.SpeedPerturb_mps)/cfg.TrimAirspeed_mps);
A3.Input.surface = surface;
A3.Input.thrust = T;
A3.Input.throttle = lin.Tau0;
A3.LinearPropulsion = lin;
A3.TrimPropulsion = prop;
A3.TrimAero = dTrim;
A3.FTrim = FTrim;
v0 = aircraft3_kinematics(A3.x0,A3.P);
T0 = lin.T0 + lin.KU.*(v0(1,:).'-lin.U0);
[A3.Finput0,A3.InitialAero] = aircraft3_trim_loads(A3,A3.x0,surface,T0);
A3.InitialPropulsion = struct('Thrust',T0,'AxialSpeed_mps',v0(1,:).');
A3.Trim = struct('IsTrimmed',true,'Status','verified_fixed_aero_affine_thrust', ...
    'ExitFlag',flag,'Mode',cfg.Mode,'Airspeed_mps',cfg.TrimAirspeed_mps, ...
    'AlphaDeg',rad2deg(z(1)),'BetaDeg',rad2deg(z(2)), ...
    'BankDeg',rad2deg(z(3)),'ElevatorDeg',rad2deg(z(4)), ...
    'JointDeg',rad2deg(xTrim(7:8)),'ThrustN',T, ...
    'OuterAileronDeg',rad2deg(surface([2 6])),'InnerAileronDeg',rad2deg(surface([5 3])), ...
    'MaxLinearAcceleration',max(abs(dx(9:11))), ...
    'MaxAngularAcceleration',max(abs(dx(12:16))), ...
    'VerticalSpeed',dx(3),'StateDerivative',dx);
A3.Timing.Trim_s = trimTime;
A3.Timing.PropulsionFit_s = propTime;
end

function [lo,hi] = commonBounds(A3)
A = A3.Aero;
lo = [-A.MaxAbsAlpha;-A.MaxAbsBeta;-pi/6;-A.MaxAbsSurface;0;-1];
hi = [ A.MaxAbsAlpha; A.MaxAbsBeta; pi/6; A.MaxAbsSurface;2; 1];
end

function [c,ceq] = constraints(res,z)
c = [];
ceq = res(z);
end

function [r,x,surface,T,F,d,dx] = evaluate(z,A3,h,cfg,xSeed,freeJoint,fixedJoint,isNatural,isCooperative)
x = xSeed;
v = cfg.TrimAirspeed_mps*[cos(z(2))*cos(z(1));sin(z(2));cos(z(2))*sin(z(1))];
bank = z(3);
x(4:5) = [bank; atan2(sin(bank)*v(2)+cos(bank)*v(3),v(1))];
x(7:8) = fixedJoint;
x(9:16) = [v;zeros(5,1)];
surface = [zeros(6,1);repmat(z(4),3,1)];
if freeJoint
    x(7:8) = z(7:8);
elseif ~isNatural
    surface([2 6]) = z(7:8);
    if isCooperative
        surface([5 3]) = z(9:10);
    end
end
T = z(5)+[0;z(6);-z(6)];
[F,d] = aircraft3_trim_loads(A3,x,surface,T);
dx = multibody_mex('rhs',h,x,F);
r = dx(9:16);
end

function [lin,trimProp] = fitPropulsion(Prop,U,T)
lin = struct('T0',T,'Tau0',zeros(3,1),'U0',U,'KTau',zeros(3,1),'KU',zeros(3,1), ...
    'TauRadius',Prop.TauRadius,'URadius',Prop.URadius, ...
    'Density',Prop.Density,'DifferenceStep',Prop.DifferenceStep,'PeakLocalError_N',0);
trimProp = struct('Thrust',zeros(3,1),'RPM',zeros(3,1), ...
    'AdvanceRatio',zeros(3,1),'Valid',false(3,1));
for i=1:3
    f = @(tau,u)aircraft3_ctcp(tau,u,Prop);
    if f(1,U(i)) < T(i)
        error('Aircraft3:TrimThrust','%c 机目标推力 %.6g N 超过满油门参考推力。','A'+i-1,T(i));
    end
    [tau,~,flag] = fzero(@(v)f(v,U(i))-T(i),[0 1]);
    [trimProp.Thrust(i),trimProp.Valid(i),n,trimProp.AdvanceRatio(i)] = aircraft3_ctcp(tau,U(i),Prop);
    trimProp.RPM(i) = 60*n;
    if flag<=0 || ~trimProp.Valid(i) || abs(trimProp.Thrust(i)-T(i))>=1e-9
        error('Aircraft3:TrimThrust','%c 机油门反查未通过 CT/CP 验收。','A'+i-1);
    end
    lin.Tau0(i) = tau;
    h = Prop.DifferenceStep;
    slopeAt = @(e)[(f(tau+e,U(i))-f(tau-e,U(i)))/(2*e); ...
        (f(tau,U(i)+e)-f(tau,U(i)-e))/(2*e)];
    slope = slopeAt(h/2);
    if max(abs(slope-slopeAt(h)))>=1e-5
        error('Aircraft3:ThrustSlope','%c 机推进斜率随差分步长变化过大。','A'+i-1);
    end
    lin.KTau(i) = slope(1);
    lin.KU(i) = slope(2);
    for dt = Prop.TauRadius*linspace(-1,1,11)
        for du = Prop.URadius*linspace(-1,1,11)
            [ctcp,valid] = aircraft3_ctcp(tau+dt,U(i)+du,Prop);
            if ~valid
                error('Aircraft3:ThrustFitDomain','%c 机推进线性窗口超出 CT/CP 有效域。','A'+i-1);
            end
            lin.PeakLocalError_N = max(lin.PeakLocalError_N,abs(T(i)+slope(1)*dt+slope(2)*du-ctcp));
        end
    end
end
if lin.PeakLocalError_N>=Prop.MaxLocalError_N
    error('Aircraft3:ThrustFitError','推进窗口最大误差 %.6g N，限值 %.6g N。', ...
        lin.PeakLocalError_N,Prop.MaxLocalError_N);
end
end

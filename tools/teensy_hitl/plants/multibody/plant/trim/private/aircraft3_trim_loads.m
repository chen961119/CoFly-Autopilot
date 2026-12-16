function [F,d] = aircraft3_trim_loads(A3,x,surface,thrust)
%AIRCRAFT3_TRIM_LOADS 配平用的无风载荷，按 A/B/C 逐机六分量打包。
% 与 SLX 相同的机体 FRD 轴和迎角限幅。重力和扭簧由动力学计算。
A = A3.Aero;
[v,w] = aircraft3_kinematics(x,A3.P);
u = v(1,:).';
side = v(2,:).';
down = v(3,:).';
Va = sqrt(u.^2+side.^2+down.^2);
VaSafe = max(Va,A.MinSpeed);
alphaRaw = atan2(down,u);
alpha = max(-A.MaxAbsAlpha,min(A.MaxAbsAlpha,alphaRaw));
beta = asin(max(-1,min(1,side./VaSafe)));
p = (w(1,:).'* (A.b/2))./VaSafe;
q = (w(2,:).'* (A.c/2))./VaSafe;
r = (w(3,:).'* (A.b/2))./VaSafe;
active = Va >= A.MinSpeed;
alpha(~active) = 0;
beta(~active) = 0;
p(~active) = 0;
q(~active) = 0;
r(~active) = 0;

daL = surface(1:3);
daR = surface(4:6);
de = surface(7:9);
CL = A.kappaL.*(A.CL0+A.CLalpha*alpha)+A.CLq*q+A.CLde*de+A.CLdaL*daL+A.CLdaR*daR;
CD = A.CD0+A.CDalpha*alpha+A.CDalpha2*alpha.^2+A.deltaCD+ ...
    A.CDdaL*daL+A.CDdaR*daR+A.CDdaL2*daL.^2+A.CDdaR2*daR.^2+A.CDde*de+A.CDde2*de.^2;
CY = A.CYbeta*beta+A.CYp*p+A.CYr*r+A.CYdaL*daL+A.CYdaR*daR+A.CY0+A.CYeta*x(7:8);
Cl = A.Clbeta*beta+A.Clp*p+A.Clr*r+ ...
    (A.kappaAL*A.CldaL).*daL+(A.kappaAR*A.CldaR).*daR+A.Cl0;
Cm = A.Cm0+A.Cmalpha*alpha+A.Cmq*q+A.Cmde*de+A.CmdaL*daL+A.CmdaR*daR;
Cn = A.Cnbeta*beta+A.Cnp*p+A.Cnr*r+A.CndaL*daL+A.CndaR*daR+A.Cn0;
coeff = [CL CD CY Cl Cm Cn];
coeff(~active,:) = 0;
qbar = 0.5*A3.Environment.rho*Va.^2;
qbar(~active) = 0;
qS = qbar*A.S;
s = sin(alpha);
c = cos(alpha);
aero = qS.*[CL.*s-CD.*c, CY, -CL.*c-CD.*s, A.b*Cl, A.c*Cm, A.b*Cn];
Fbody = aero;
Fbody(:,1) = Fbody(:,1)+thrust;
F = reshape(Fbody.',18,1)+A3.Input.externalWrench;
assert(all(isfinite(F)),'Aircraft3:NonfiniteLoad','配平或初始载荷含非有限值。');

% Valid 同时检查配平的工程范围，Reason 保留模型的低速诊断。
surfacesInRange = all(abs(reshape(surface,3,3))<=A.MaxAbsSurface,2);
valid = active & u>0 & abs(alphaRaw)<=A.MaxAbsAlpha & ...
    abs(beta)<=A.MaxAbsBeta & surfacesInRange;
d = struct('Va',Va,'Alpha',alpha,'Beta',beta,'Qbar',qbar, ...
    'AirVelocityBody',v,'RateHat',[p q r].','Coeff',coeff.', ...
    'Valid',valid,'Reason',uint32(2*~active));
end

function [Aero,Prop,Environment] = aircraft3_init_aeroprop(Vehicle)
%AIRCRAFT3_INIT_AEROPROP 固定气动数据和配平所用推进参考数据。
Aero.S = Vehicle.S_m2;
Aero.b = Vehicle.Span_m;
Aero.c = Vehicle.Chord_m;
% 纵向零项、静导数和俯仰率导数
Aero.CL0 = 0.34008430000000001;
Aero.CLalpha = 4.6470114396652233;
Aero.CD0 = 0.040261650000000003;
Aero.CDalpha = 0.1403369209869457;
Aero.CDalpha2 = 1.001390865658647;
Aero.Cm0 = 0.0098342740000000005;
Aero.Cmalpha = -0.37225136704584999;
Aero.CLq = 5.7225859999999997;
Aero.Cmq = -4.0080850000000003;

% 横航向静动导数，角速率项使用无量纲 p_hat、q_hat、r_hat
Aero.CYbeta = -0.20496485095361211;
Aero.Clbeta = 0.01727590651766462;
Aero.Cnbeta = 0.11581227425657969;
Aero.CYp = 0.080146999999999996;
Aero.CYr = 0.18115400000000001;
Aero.Clp = -0.50678500000000004;
Aero.Clr = 0.19926022900000001;
Aero.Cnp = -0.029645999999999999;
Aero.Cnr = -0.079580999999999999;

% 舵面导数，舵角用 rad，daL/daR 是每机自己的左、右副翼
Aero.CLde = 0.18114003397281461;
Aero.Cmde = -0.62458083410587439;
Aero.CldaL = 0.26367331520637072;
Aero.CmdaL = -0.195562842718635;
Aero.CndaL = 0.003892779395198079;
Aero.CldaR = -0.26367331520637072;
Aero.CmdaR = -0.195562842718635;
Aero.CndaR = -0.003892779395198079;
Aero.CLdaL = 1.333222798701801;
Aero.CLdaR = 1.333222798701801;
Aero.CDdaL = 0.072270719038180553;
Aero.CDdaR = 0.072270719038180553;
Aero.CDdaL2 = 0.41714653117662748;
Aero.CDdaR2 = 0.41714653117662748;
Aero.CYdaL = -0.01510978514218226;
Aero.CYdaR = 0.01510978514218226;
Aero.CDde = -0.002618302532188841;
Aero.CDde2 = 0.046804611535292563;

% 零迎角、零侧滑、平直三机、零舵偏的 NLLT 修正，顺序 A/B/C
Aero.kappaL = [1.334243353940296;1.1813323508524323;1.1813323508524323];
Aero.deltaCD = [-0.0054069322967282112;-0.0027791642371234188;-0.0027791642371234188];
Aero.kappaAL = [1.0615851777860379;0.99068422804900058;1.0762724083204436];
Aero.kappaAR = [1.0615851777860379;1.0762724083204436;0.99068422804900058];
Aero.CY0 = [9.4020084224165847e-05;0.00010013605442176869;9.5004859086491724e-05];
Aero.Cl0 = [0.00013589893100097178;-0.014681887485152791;0.014959939531368101];
Aero.Cn0 = [5.583846236907461e-05;-0.00058150091782744825;0.00069673685347154722];

% NLLT 两列斜率，行 A/B/C，列 AB/AC，单位 1/rad。平直为零角参考。
package = fileparts(fileparts(mfilename('fullpath')));
jointCY = load(fullfile(package,'parameters','joint_cy.mat'),'KCY','BodyOrder','JointOrder');
assert(isequal(jointCY.BodyOrder,Vehicle.BodyOrder(:)) && ...
    isequal(jointCY.JointOrder,["AB";"AC"]),'Aircraft3:JointCYOrder','关节侧力矩阵顺序不符。');
validateattributes(jointCY.KCY,{'double'},{'real','finite','size',[3 2]});
Aero.CYeta = jointCY.KCY;

% 低速保护和配平验收边界。迎角限幅与 SLX 的 ±10° 一致
Aero.MinSpeed = 0.5;
Aero.MaxAbsAlpha = 0.17453292519943295;
Aero.MaxAbsBeta = 0.087266462599716474*2;
Aero.MaxAbsSurface = 0.3490658503988659;

% 两条计算链使用同一密度。重力由飞机总体参数给出。
Environment.rho = 1.225;
Environment.g = Vehicle.Case.gNED(3);
Environment.windNED = zeros(3,1);

% 推进定基参考。01 报告前飞 CT/CP 表按进距比 J 一维插值。
% 配平后用它反查各机油门并求局部斜率。113.8 W 已是轴功率。
% SLX 只读取 Linear3 的基准和斜率，按油门、轴向空速计算逐机推力。
Prop.Diameter_m = 0.254;
Prop.MaxShaftPower_W = 113.8;
Prop.ThrottleExponent = 2.4;
Prop.AdvanceRatio = (0:0.05:0.8).';
Prop.CT = [.06516; .06369; .06198; .06002; .05775; .05517; .05223; .04891; ...
           .04517; .04101; .03639; .03133; .02584; .01994; .01367; .00709; .00028];
Prop.CP = [.02555; .02549; .02541; .02529; .02513; .02491; .02460; .02418; ...
           .02360; .02282; .02178; .02042; .01869; .01654; .01399; .01108; .00794];
Prop.Density = Environment.rho;
Prop.TauRadius = 0.02;
Prop.URadius = 1;
Prop.DifferenceStep = 1e-4;
Prop.MaxLocalError_N = 0.01;
end

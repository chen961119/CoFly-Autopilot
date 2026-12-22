function [P, x0] = multibody_prepare_model(Case)
%MULTIBODY_PREPARE_MODEL 将人可编辑的 Case 工况转成固定字段数值参数 P 和 x0。
% 仅在 MATLAB/Simulink 每次仿真开始前执行，不进入动力学 RHS、也不迁移到 C++。
%
% 数据接口约定：
%   P.N            : int32，机体数；
%   P.parent/side/mode : int32 N×1；侧别 1左/2右，模式1滚转/2俯仰/3双轴；
%   P.dof          : int32 N×1，根机为0，其他取1或2；
%   P.joint_start  : int32 N×1，本关节在活动角 eta 的首个索引(从1开始)；
%   P.active_axis  : int32 m×1，完整 [phi2,theta2,...] 中活动轴的编号；
%   P.m, P.n       : int32，活动关节维数 m，独立速度总维数 n=6+m；
%   P.mass, P.inertia, P.r_parent, P.r_child,
%   P.k_full, P.eta0_full, P.gNED：物理参数，全部 double。
%
% 注意：MATLAB -> C++ 是字段语义映射，不是内存布局兼容。
% C++ 包装层将 1-based 的 parent/joint_start/active_axis 转换为 0-based。
multibody_validate_config(Case);
N = double(Case.N);
E = N-1;
dof = zeros(N,1,'int32');
start = zeros(N,1,'int32');
for i=2:N
    if Case.mode(i) == 3
        dof(i) = int32(2);
    else
        dof(i) = int32(1);
    end
end
m = sum(double(dof));
active_axis = zeros(m,1,'int32');
next = 1;
for i=2:N
    start(i) = int32(next); % 0, 1, 1/2, 2/3/4,...
    fullRoll = int32(2*(i-2)+1); % 1 3 5 7 ...
    fullPitch = int32(2*(i-2)+2); % 2 4 6 8 ...
    % 如果是单滚转
    if Case.mode(i)==1
        active_axis(next)=fullRoll; % 1 3 5 7  ...
        next=next+1;
    % 如果是单俯仰
    elseif Case.mode(i)==2
        active_axis(next)=fullPitch; % 2 4 6 8 ...
        next=next+1;
    % 如果是双自由度
    else
        active_axis(next)=fullRoll;
        active_axis(next+1)=fullPitch; % 1 2 3 4 5 ...
        next=next+2;
    end
end

% 读取质量及惯量
P.mass = double(Case.mass(:));
P.inertia = double(Case.inertia);

% 初始化刚体块对角质量矩阵（只执行一次）
P.Mblk = zeros(6*N,6*N);

for i = 1:N
    rowsV = 6*(i-1)+(1:3);
    rowsW = 6*(i-1)+(4:6);

    P.Mblk(rowsV,rowsV) = P.mass(i)*eye(3);
    P.Mblk(rowsW,rowsW) = P.inertia(:,:,i);
end

P.N = int32(N); % 机体数目
P.m = int32(m); % 铰链活动自由度
P.n = int32(6+m); % 总自由度
P.parent = int32(Case.parent(:)); % 第i个机体的父机体编号的总向量
P.side = int32(Case.side(:)); % 第i个机体左为1，右为2
P.mode = int32(Case.mode(:)); % 第i个机体关于父机体的铰链 0 1 2 3 ，其中0是没有铰链，仅1号机体对应0
P.dof = dof; % 第i个机体相对前一机体的相对自由度
P.joint_start = start;
P.active_axis = active_axis;
P.mass = double(Case.mass(:));
P.inertia = double(Case.inertia);
P.r_parent = double(Case.r_parent); % 从「父机质心」指向「第 i 处铰链点」的向量
P.r_child = double(Case.r_child); % 从「第 i 处铰链点」指向「子机 i 质心」的向量
P.k_full = double(Case.k_full(:)); % 铰链的刚度系数定义
P.eta0_full = double(Case.eta0_full(:)); % 铰链的0力点偏置
P.gNED = double(Case.gNED(:));
% ---------- 构造初始状态 x0，所有初值均为实际单位（m,rad,m/s,rad/s） ----------
r0 = get_initial(Case,'initial_position_NED',3);
theta0 = get_initial(Case,'initial_euler',3);
v0 = get_initial(Case,'initial_body_velocity',3);
omega0 = get_initial(Case,'initial_body_rate',3);
angFull0 = get_initial(Case,'initial_angles_full',2*E);
rateFull0 = get_initial(Case,'initial_rates_full',2*E);
% 锁止角不能具有非零状态；锁止弹簧平衡角可不为零，但不进入活动坐标。
locked = true(2*E,1);
locked(double(active_axis)) = false;
if any(abs(angFull0(locked))>1e-12) || any(abs(rateFull0(locked))>1e-12)
    error('multibody_prepare_model: 被锁定的转轴初始角和初始角速度必须为零。');
end
eta0 = angFull0(double(active_axis));
etadot0 = rateFull0(double(active_axis));
q0 = [r0;theta0;eta0];
w0 = [v0;omega0;etadot0];
x0 = [q0;w0];
if numel(x0) ~= 2*double(P.n)
    error('multibody_prepare_model: 初始状态维度生成失败。');
end
end

function out = get_initial(Case,name,num)
% 配置阶段才允许使用动态字段和默认初始值；数值核心绝不使用。
if isfield(Case,name)
    tmp = Case.(name);
    out = double(tmp(:));
else
    out = zeros(num,1);
end
if numel(out)~=num || any(~isfinite(out))
    error('multibody_prepare_model: %s 必须有 %d 个有限数值。',name,num);
end
end

function [T10, Dinv] = multibody_euler_zyx(theta1)
%MULTIBODY_EULER_ZYX 根机 ZYX 欧拉角对应的被动旋转和运动学矩阵。
%#codegen
% 输入：theta1=[phi; theta; psi]（滚转、俯仰、偏航，单位 rad）。
% 输出：
%   T10  : 从 NED 惯性系分量到根机机体系分量的被动旋转矩阵；
%   Dinv : [phi_dot;theta_dot;psi_dot]=Dinv*[p;q;r]。
%
% 与 1106 报告一致：T10 = Lx(phi)*Ly(theta)*Lz(psi)。
% 本函数适用于 cos(theta) 不接近 0 的 ZYX 欧拉角工作区域。
phi = theta1(1); theta = theta1(2); psi = theta1(3);
cp = cos(phi); sp = sin(phi);
ct = cos(theta); st = sin(theta);
cy = cos(psi); sy = sin(psi);
Lx = [1,0,0; 
      0,cp,sp;  
      0,-sp,cp];
Ly = [ct,0,-st; 
      0,1,0; 
      st,0,ct];
Lz = [cy,sy,0; 
      -sy,cy,0; 
      0,0,1];
T10 = (Lx*Ly)*Lz;
% 这里不人为设置近奇异位置的替代值，以免隐藏数学模型的失效。
if abs(ct) < 1.0e-10
    error('multibody_euler_zyx: ZYX Euler singularity.');
end
Dinv = [1, sp*st/ct, cp*st/ct; ...
        0, cp,       -sp; ...
        0, sp/ct,     cp/ct];
end

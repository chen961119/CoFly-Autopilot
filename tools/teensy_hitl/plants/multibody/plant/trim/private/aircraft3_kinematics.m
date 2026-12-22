function [velBody,ratesBody,TAbs,positionNED] = aircraft3_kinematics(x,P)
%aircraft3_kinematics - 恢复三机单滚转拓扑的逐机质心运动学
%   [V,W,T,R] = aircraft3_kinematics(X,P) 从16维X恢复A/B/C运动学。
%   V/W为各机自身FRD体系线速/角速，T将NED转换至各机体系。
%   R各列为NED质心位置；输入速度是地速，风由气动函数扣除。
%   仅支持N=3、parent=[0;1;1]、mode=[0;1;1]，不替代通用动力学。
%
%   See also aircraft3_aero, aircraft3_loads
%#codegen
assert(numel(x)==16 && P.N==3 && P.m==2 && P.n==8);
assert(P.parent(2)==1 && P.parent(3)==1 && ...
    P.mode(2)==1 && P.mode(3)==1);
velBody=zeros(3,3); ratesBody=zeros(3,3);
TAbs=zeros(3,3,3); positionNED=zeros(3,3);
TAbs(:,:,1)=multibody_euler_zyx(x(4:6));
velBody(:,1)=x(9:11);
ratesBody(:,1)=x(12:14);
positionNED(:,1)=x(1:3);
for i=2:3
    phi=x(5+i);
    cp=cos(phi); sp=sin(phi);
    Trel=[1,0,0;0,cp,sp;0,-sp,cp];       % 父机 -> 子机被动滚转旋转
    TAbs(:,:,i)=Trel*TAbs(:,:,1);
    ratesBody(:,i)=Trel*ratesBody(:,1)+[x(13+i);0;0];
    % 父CG到铰链、铰链到子CG两段的运输速度分别加入一次。
    % 气动函数之后不再增加omega叉乘r，避免重复力臂运动。
    velBody(:,i)=Trel*(velBody(:,1) + ...
        cross(ratesBody(:,1),P.r_parent(:,i))) + ...
        cross(ratesBody(:,i),P.r_child(:,i));
    positionNED(:,i)=positionNED(:,1) + ...
        TAbs(:,:,1).'*P.r_parent(:,i)+TAbs(:,:,i).'*P.r_child(:,i);
end
end

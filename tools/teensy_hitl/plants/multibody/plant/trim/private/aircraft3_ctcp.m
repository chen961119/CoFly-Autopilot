function [T,valid,n,J] = aircraft3_ctcp(tau,u,Prop)
%AIRCRAFT3_CTCP 用初始化提供的前飞桨表求单机推力，u 为轴向空速。
D = Prop.Diameter_m;
rho = Prop.Density;
power = Prop.MaxShaftPower_W*max(0,min(1,tau))^Prop.ThrottleExponent;
if power < 1e-9
    T = 0;
    n = 0;
    J = 0;
    valid = abs(u)<1e-6 && tau>=0 && tau<=1;
    return
end

grid = Prop.AdvanceRatio;
limit = grid(end);
lo = 0;
hi = max(400,(power/(rho*D^5*Prop.CP(end)))^(1/3)*2);
for k = 1:45
    n = (lo+hi)/2;
    J = u/max(n*D,1e-9);
    cp = interp1(grid,Prop.CP,max(0,min(limit,J)),'linear');
    if rho*n^3*D^5*cp > power
        hi = n;
    else
        lo = n;
    end
end

n = (lo+hi)/2;
J = u/max(n*D,1e-9);
valid = J>=0 && J<=limit && tau>=0 && tau<=1;
ct = interp1(grid,Prop.CT,max(0,min(limit,J)),'linear');
T = rho*n^2*D^4*ct;
end

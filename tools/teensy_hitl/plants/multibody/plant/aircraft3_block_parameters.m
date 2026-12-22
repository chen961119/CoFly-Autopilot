function vars=aircraft3_block_parameters(a,x)
% 在初始化时校验固定输入，再交给标准块和 C/MEX。
validateattributes(x,{'double'},{'real','finite','size',[16 1]});
validateattributes(a.Environment.rho,{'double'},{'real','finite','positive','scalar'});
validateattributes(a.Input.surface,{'double'},{'real','finite','size',[9 1]});
validateattributes(a.Input.throttle,{'double'},{'real','finite','size',[3 1]});
validateattributes(a.Input.externalWrench,{'double'},{'real','finite','size',[18 1]});
for name = ["S","b","c","MinSpeed"]
    validateattributes(a.Aero.(name),{'double'},{'real','finite','positive','scalar'});
end
assert(all(structfun(@(v) ~isnumeric(v) || all(isfinite(v(:))),a.Aero)), ...
    'Aircraft3:AeroParameters','气动参数必须为有限值。');
linear = struct();
for name = ["T0","Tau0","U0","KTau","KU"]
    value = a.LinearPropulsion.(name);
    validateattributes(value,{'double'},{'real','finite','size',[3 1]});
    linear.(name) = value;
end
vars=struct('P3',a.P,'Aero3',a.Aero, ...
    'Rho3',a.Environment.rho,'External3',a.Input.externalWrench, ...
    'X03',x,'Surface3',a.Input.surface,'Throttle3',a.Input.throttle, ...
    'Linear3',linear);
for i=2:3
    vars.(sprintf('ParentCross%d',i))=omegaCross(a.P.r_parent(:,i));
    vars.(sprintf('ChildCross%d',i))=omegaCross(a.P.r_child(:,i));
end
end

function M=omegaCross(r)
% 以常系数矩阵表示 omega × r。
M=[0 r(3) -r(2);-r(3) 0 r(1);r(2) -r(1) 0];
end

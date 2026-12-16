function multibody_validate_config(Case)
%MULTIBODY_VALIDATE_CONFIG 仿真前校验用户提供的 N 机物理工况。
% 注意：本函数仅供 config/ 在初始化时调用，不属于可移植 C++ 动力学核心。
% 对于关键物理参数，宁愿报错也不要默默补充可能错误的默认值。
required = {'N','parent','side','mode','mass','inertia', ...
            'r_parent','r_child','k_full','eta0_full','gNED'};
for k = 1:numel(required)
    if ~isfield(Case,required{k})
        error('multibody_validate_config: 缺少必要字段 Case.%s',required{k});
    end
end
N = double(Case.N);
if ~isscalar(N) || ~isfinite(N) || N < 1 || N ~= floor(N)
    error('multibody_validate_config: N 必须为正整数。');
end
E = N-1;
parent = double(Case.parent(:));
side = double(Case.side(:));
mode = double(Case.mode(:));
mass = double(Case.mass(:));
if numel(parent) ~= N || numel(side) ~= N || ...
        numel(mode) ~= N || numel(mass) ~= N
    error('multibody_validate_config: parent/side/mode/mass 长度必须等于 N。');
end
if parent(1) ~= 0 || side(1) ~= 0 || mode(1) ~= 0
    error('multibody_validate_config: 根机 parent/side/mode 必须都是 0。');
end
for i = 2:N
    if ~isfinite(parent(i)) || parent(i) ~= floor(parent(i)) || ...
            parent(i) < 1 || parent(i) >= i
        error('multibody_validate_config: 机体 %d 的父机必须满足 1<=parent(i)<i。',i);
    end
    if ~ismember(side(i),[1 2]) || ~ismember(mode(i),[1 2 3])
        error('multibody_validate_config: 机体 %d 的 side 必须为1/2，mode必须为1/2/3。',i);
    end
end
if any(~isfinite(mass)) || any(mass<=0)
    error('multibody_validate_config: 所有机体质量必须为有限正数。');
end
if ~isequal(size(Case.inertia),[3 3 N])
    % 特别兼容 N=1 时 MATLAB 可能将 3×3×1 简化成 3×3。
    if ~(N==1 && isequal(size(Case.inertia),[3 3]))
        error('multibody_validate_config: inertia 必须为 3×3×N。');
    end
end
for i=1:N
    I = double(Case.inertia(:,:,i));
    if any(~isfinite(I(:))) || norm(I-I.', 'fro') > 1e-10*max(1,norm(I,'fro'))
        error('multibody_validate_config: 第 %d 架机惯量必须是有限对称矩阵。',i);
    end
    [~,p] = chol((I+I.')/2);
    if p ~= 0
        error('multibody_validate_config: 第 %d 架机质心惯量必须正定。',i);
    end
end
if ~isequal(size(Case.r_parent),[3 N]) || ...
        ~isequal(size(Case.r_child),[3 N])
    error('multibody_validate_config: r_parent/r_child 必须为 3×N。');
end
if any(~isfinite(Case.r_parent(:))) || any(~isfinite(Case.r_child(:)))
    error('multibody_validate_config: 力臂不允许包含 NaN/Inf。');
end
if numel(Case.k_full)~=2*E || numel(Case.eta0_full)~=2*E
    error('multibody_validate_config: k_full/eta0_full 必须是 2(N-1) 个潜在机械轴参数。');
end
if any(~isfinite(Case.k_full(:))) || any(Case.k_full(:)<0) || ...
        any(~isfinite(Case.eta0_full(:)))
    error('multibody_validate_config: 扭簧刚度必须非负有限，平衡角必须有限。');
end
if numel(Case.gNED)~=3 || any(~isfinite(Case.gNED(:)))
    error('multibody_validate_config: gNED 必须是有限的 3×1 向量。');
end
% 可选初始状态的形状由 prepare_model 统一检查。
end

function [wire, joints] = aircraft3HilState(x,p)
% Node columns A=1, B=2, C=3. CoFly nominal public Euler/FRD convention.
%#codegen
[v,w,t] = aircraft3_kinematics(x,p);
wire = zeros(7,3);
for i = 1:3
    r = t(:,:,i).';
    c = hypot(r(1,1),r(2,1));
    assert(c > 1e-10,'Unsupported CoFly Euler singularity.');
    attitude = [atan2(r(3,2),r(3,3));atan2(-r(3,1),c);atan2(r(2,1),r(1,1))];
    wire(:,i) = [rad2deg(attitude);rad2deg(w(:,i));norm(v(:,i))];
end
joints = rad2deg([x(7:8),x(15:16)]);
assert(all(isfinite(wire(:))) && all(isfinite(joints(:))));
end

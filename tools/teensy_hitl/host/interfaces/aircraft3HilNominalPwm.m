function [pwm,u] = aircraft3HilNominalPwm(raw)
%#codegen
% CoFlyHIL261103 software-only mapping, frozen actuator and control defaults.
pwm=reshape(raw,5,3);
assert(all(pwm(:)>=1000 & pwm(:)<=2000));
offset=double(pwm)-1500;
u=zeros(12,1);
u(1:3)=-offset(1,:).'*(25/400*pi/180);
u(4:6)=offset(2,:).'*(25/400*pi/180);
u(7:9)=offset(3,:).'*(0.090909*pi/180);
u(10:12)=max(0,min(1,offset(4,:).'/500));
end

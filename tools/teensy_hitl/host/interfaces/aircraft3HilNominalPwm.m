function [pwm,u] = aircraft3HilNominalPwm(raw)
%#codegen
% 仅用于三机 mock 默认标定的离线回放。SIL/bench 请使用 out.surfaceInputLog。
pwm=reshape(raw,5,3);
assert(all(pwm(:)>=1000 & pwm(:)<=2000));
cmd=(double(pwm)-1500)/500;
cmd(1,:)=-cmd(1,:); % mock CH1 rev=-1
u=zeros(12,1);
for ch=1:3
    up=12;down=24;
    if ch==3,up=15;down=30;end
    q=cmd(ch,:).';
    u(3*ch-2:3*ch)=deg2rad(min(q,0)*up+max(q,0)*down);
end
u(10:12)=max(0,cmd(4,:).');
end

function [file,name,folder]=coflyModelPath(root,plant,mode,n)
folder=fullfile(root,'build','models',sprintf('n%d',n));
if strcmp(mode,'rc_test')
    name='Test_RC_Joystick';
else
    name=sprintf('CoFly_%s_%d_RT',plant,n);
    if strcmp(mode,'rc_joystick'),name=[name '_RC'];end
end
file=fullfile(folder,[name '.slx']);
end

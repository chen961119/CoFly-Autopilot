function plantInput=addSurfaceModel(m,n,continuous,flexible)
% 在每份生成的模型里保存舵面行程。角度正幅值顺序为副翼上/下、升降舵上/下。
udp='UDP_transaction_at_2ms';
sub=[m '/' udp];
codec='CoFly V2 encode and decode MEX';
if continuous
    port=2; output=n+6;
    pos=[242 462 397 538]; logpos=[456 420 591 451];
    % 从模板中仅替换原 1500 us 固定比例换算，保留原 PWM 监视与记录。
    old='Nominal_PWM_to_plant';
    delete_line(m,[udp '/1'],[old '/1'])
    delete_line(m,[old '/1'],'LoadChain/2')
    delete_line(m,[old '/2'],'LoadChain/3')
    delete_block([m '/' old])
else
    port=4; output=n+7;
    pos=[665 98 810 170]; logpos=[825 248 976 277];
end
add_block('built-in/Outport',[sub '/Normalized_controls'],'Port',num2str(port),...
    'Position',[890 603 920 617])
add_line(sub,sprintf('%s/%d',codec,output),'Normalized_controls/1','autorouting','on')
travel=[12 24 15 30];
if flexible, travel(3:4)=[20 20]; end
add_block('built-in/S-Function',[m '/Surface_angles'],'FunctionName','surface_sfun',...
    'Parameters',sprintf('%d, %s',n,mat2str(travel)),'Position',pos,...
    'BackgroundColor','lightBlue','AttributesFormatString',sprintf('Ail up/down, Elev up/down (deg)\n%%<Parameters>'))
add_line(m,sprintf('%s/%d',udp,port),'Surface_angles/1','autorouting','on')
add_block('built-in/ToWorkspace',[m '/surfaceInputLog'],'VariableName','surfaceInputLog',...
    'SaveFormat','Timeseries','MaxDataPoints','inf','ShowName','off','Position',logpos)
add_line(m,'Surface_angles/1','surfaceInputLog/1','autorouting','on')
plantInput='Surface_angles/1';
% flexible 在单步求解器内部更新舵机，用于同步绝对舵角记录与离线回放。
if ~flexible
    if continuous
        servoPos=[245 610 395 666]; actualPos=[455 617 590 648];
    else
        servoPos=[665 228 810 272]; actualPos=[825 285 976 310];
    end
    add_block('built-in/S-Function',[m '/Servo_dynamics'],'FunctionName','servo_sfun',...
        'Parameters',num2str(n),'Position',servoPos,'BackgroundColor','lightBlue',...
        'AttributesFormatString','First-order lag, tau 20 ms')
    add_line(m,plantInput,'Servo_dynamics/1','autorouting','on')
    plantInput='Servo_dynamics/1';
    add_block('built-in/ToWorkspace',[m '/surfaceActualLog'],'VariableName','surfaceActualLog',...
        'SaveFormat','Timeseries','MaxDataPoints','inf','ShowName','off','Position',actualPos)
    add_line(m,plantInput,'surfaceActualLog/1','autorouting','on')
end
if continuous
    add_block('built-in/Demux',[m '/Surfaces_and_throttle'],'Outputs','[9 3]',...
        'Position',[412 470 417 530],'ShowName','off')
    add_line(m,plantInput,'Surfaces_and_throttle/1','autorouting','on')
    add_line(m,'Surfaces_and_throttle/1','LoadChain/2','autorouting','on')
    add_line(m,'Surfaces_and_throttle/2','LoadChain/3','autorouting','on')
end
end

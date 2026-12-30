function exportFullRuns(base,output,ids)
% Export every native sample in the stored, unmodified SIL time series.
% Run in the archive root after adding tools/teensy_hitl/calibration/pitch_inner.
if nargin<1, base=pwd; end
if nargin<2, output=fullfile(base,'original'); end
if nargin<3, ids=1:93; end
if ~isfolder(output), mkdir(output); end
C=readcell(fullfile(base,'tables','conditions.csv'),'Encoding','UTF-8','Delimiter',',');
C=C(2:end,:);
assert(size(C,1)==93 && size(C,2)==41);
font='Microsoft YaHei';
dark=[.07 .20 .29]; abc=[.09 .35 .72;.77 .23 .11;.00 .49 .39];
colors=[abc;dark];
for id=ids
    ti=tic;
    row=string(C(id,:));
    assert(str2double(row(1))==id)
    T=str2double(row(5)); n=round(T*500);
    f=fullfile(base,row(end)); d=fileparts(f);
    raw=readmatrix(f,'NumHeaderLines',1);
    assert(size(raw,1)==n && all(isfinite(raw),'all'))
    t=raw(:,1);
    assert(max(abs(t-(0:n-1)'/500))<1e-7)
    e=[]; wings=[];
    if id<=14
        [~,stem]=fileparts(f); sid=extractAfter(stem,'motion_');
        r=readmatrix(fullfile(d,'roll_traces.csv'),'NumHeaderLines',1);
        slow=readmatrix(fullfile(d,"speed_"+sid+".csv"),'NumHeaderLines',1);
        extraFile=fullfile(d,"extra_"+sid+".csv");
        if ~isfile(extraFile)
            extraFile=fullfile(fileparts(output),'early_extra',row(2),"extra_"+sid+".csv");
        end
        extra=readmatrix(extraFile,'NumHeaderLines',1);
        assert(size(extra,1)==n/10 && size(extra,2)==7)
        a=extra(:,2:4); q=extra(:,5:7);
        air=slow(:,1); p=raw(:,2:4); margin=raw(:,6:7); wings=raw(:,9:14);
        tt=r(:,1); ts=tt;
        phi=r(:,3+mod(id-1,7)); cmd=r(:,2);
        thetaRef=rad2deg(slow(:,5)); rate='50';
    else
        r=readmatrix(fullfile(d,'tracking.csv'),'NumHeaderLines',1);
        a=raw(:,2:4); p=raw(:,5:7); q=raw(:,8:10);
        air=raw(:,11); margin=raw(:,13:14); ts=t;
        tt=r(:,1); phi=r(:,3); cmd=r(:,2); thetaRef=r(:,4); rate='500';
        if isfile(fullfile(d,'elevator.csv'))
            u=readmatrix(fullfile(d,'elevator.csv'),'NumHeaderLines',1);
            assert(size(u,1)==n && max(abs(u(:,1)-t))<1e-7)
            e=u(:,2:4);
        end
    end
    assert(numel(tt)==n/10 && max(abs(tt-(0:n/10-1)'/50))<1e-7)
    assert(nnz(margin(:,1)<=0)==str2double(row(34)) && nnz(margin(:,2)<=0)==str2double(row(35)))
    h=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1140 1510],...
        'Name',sprintf('三机柔性 SIL  %02d  %s  %s',id,row(2),row(3)),'NumberTitle','off',...
        'PaperPositionMode','auto','InvertHardcopy','off');
    endFig=onCleanup(@() close(h));
    textline=@(pos,txt,sz,color,weight) annotation(h,'textbox',pos,'String',txt,...
        'Interpreter','none','FontName',font,'FontSize',sz,'Color',color,...
        'FontWeight',weight,'VerticalAlignment','middle','EdgeColor','none','Margin',0);
    textline([.055 .954 .93 .035],sprintf('三机柔性 SIL    /    %02d     %s      %s       %g s',id,row(2),row(3),T),18,dark,'bold');
    str=sprintf('滚转 %s    俯仰 %s    油门 %s    升降舵/副翼纯延迟 %s/%s ms    舵面 %s Hz    差动阻尼 %s',row(9),row(10),row(6),row(11),row(12),row(13),row(17));
    textline([.055 .931 .93 .025],str,11,dark,'normal');
    if row(10)=="PID"
        str=sprintf('俯仰角速度环   Kp %s    Ki %s    Kd %s    Kff %s',row(26),row(27),row(28),row(29));
    else
        str=sprintf('INDI    Gqe %s    Kq %s    估计延迟 %s s    低通 %s Hz',row(30),row(31),row(32),row(33));
    end
    if row(9)=="IBS", str=sprintf('%s      IBS 同相/反相 %s/%s',str,row(18),row(19)); end
    textline([.055 .91 .93 .022],str,10,dark,'normal');
    tags={'━  A 机 / 整机滚转','━  B 机','━  C 机','- -  姿态指令'};
    for b=1:4
        textline([.088+.222*(b-1) .881 .22 .024],tags{b},11,colors(b,:),'bold');
    end
    count=6+~isempty(e)+2*~isempty(wings);
    tiles=.84/count;
    for b=1:count
        u=h;
        ax=axes('Parent',u,'Position',[.091 .03+tiles*(count-b)+.014 .877 tiles-.037],...
            'NextPlot','add','Box','off','XLim',[0 T],'YGrid','on','XGrid','on',...
            'GridAlpha',.20,'GridColor',[.4 .51 .58],'FontSize',10,...
            'FontName',font,'XColor',dark,'YColor',dark,'ColorOrder',colors);
        if b==1
            plot(ax,tt,phi,'Color',abc(1,:),'LineWidth',1.3);
            plot(ax,tt,cmd,'--','Color',dark,'LineWidth',1.1);
            name='整机滚转角 (°)    /    50 Hz';
        elseif b==2
            plot(ax,ts,a,'LineWidth',1.0);
            plot(ax,tt,thetaRef,'--','Color',dark,'LineWidth',1.1);
            name=['三机俯仰角 (°)    /    ',rate,' Hz    ·    指令 50 Hz'];
        elseif b==3
            plot(ax,t,p,'LineWidth',.95);
            name='三机滚转角速度 p (°/s)    /    500 Hz';
        elseif b==4
            plot(ax,ts,q,'LineWidth',.95);
            name=['三机俯仰角速度 q (°/s)    /    ',rate,' Hz'];
        elseif b==5
            plot(ax,ts,air,'Color',abc(1,:),'LineWidth',1.15);
            name=['A 机空速 (m/s)    /    ',rate,' Hz'];
        elseif b==count
            plot(ax,t,margin(:,1),'Color',abc(1,:),'LineWidth',1);
            plot(ax,t,margin(:,2),'Color',abc(2,:),'LineWidth',1);
            name='PWM 端点余量 (μs)    /    500 Hz    ·    蓝色为副翼，橙色为升降舵，零表示触限';
            yl=ylim(ax); ylim(ax,[-.035*yl(2) yl(2)]);
        elseif ~isempty(e)
            plot(ax,t,e,'LineWidth',.95);
            name='升降舵实际角度相对初始配平的变化 (°)    /    500 Hz';
        else
            plot(ax,t,wings(:,(b-5):2:6),'LineWidth',.95);
            side={'左','右'};
            name=[side{b-5},'副翼实际角度相对初始配平的变化 (°)    /    500 Hz'];
        end
        ax.Title.String=name;
        ax.TitleHorizontalAlignment='left';
        ax.Title.FontSize=11;
        ax.Title.Color=dark;
        ax.Title.Interpreter='none';
        if b==count, xlabel(ax,'仿真时间 (s)','FontName',font,'FontSize',11); end
    end
    file=fullfile(output,sprintf('%02d',id));
    savefig(h,[file '.fig']);
    print(h,[file '.png'],'-dpng','-r105');
    clear endFig
    fprintf('Exported %02d   %d samples   %.2f s\n',id,n,toc(ti))
end
end

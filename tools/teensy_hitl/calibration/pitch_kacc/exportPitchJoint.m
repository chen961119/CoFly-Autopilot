function exportPitchJoint(base,output,ids)
% Export every native sample in the stored, unmodified SIL time series.
% Run from the result folder after addpath("code").
if nargin<1, base=pwd; end
if nargin<2, output=fullfile(base,'original'); end
if nargin<3, ids=1:size(readcell(fullfile(base,'tables','conditions.csv'),'Encoding','UTF-8'),1)-1; end
if ~isfolder(output), mkdir(output); end
C=readcell(fullfile(base,'tables','conditions.csv'),'Encoding','UTF-8','Delimiter',',');
C=C(2:end,:);
assert(size(C,1)>=max(ids) && size(C,2)>=8);
font='Microsoft YaHei';
dark=[.07 .20 .29]; abc=[.09 .35 .72;.77 .23 .11;.00 .49 .39];
colors=[abc;dark];
for id=ids
    ti=tic;
    row=string(C(id,:));
    assert(str2double(row(1))==id)
    T=str2double(row(4)); n=round(T*500);
    f=fullfile(base,row(end)); d=fileparts(f);
    raw=readmatrix(f,'NumHeaderLines',1);
    assert(size(raw,1)==n && all(isfinite(raw),'all'))
    t=raw(:,1);
    assert(max(abs(t-(0:n-1)'/500))<1e-7)
    r=readmatrix(fullfile(d,'tracking.csv'),'NumHeaderLines',1);
    a=raw(:,2:4); p=raw(:,5:7); q=raw(:,8:10);
    air=raw(:,11); margin=raw(:,13:14); ts=t;
    tt=r(:,1); phi=r(:,3); cmd=r(:,2); thetaRef=r(:,4); rate='500';
    u=readmatrix(fullfile(d,'elevator.csv'),'NumHeaderLines',1);
    assert(size(u,1)==n && max(abs(u(:,1)-t))<1e-7)
    e=u(:,2:4);
    da=readmatrix(fullfile(d,'aileron.csv'),'NumHeaderLines',1);
    segments=readmatrix(fullfile(d,'segments.csv'),'NumHeaderLines',1);
    assert(isequal(segments(:,1),tt) && isequal(da(:,1),t));
    air=u(:,8:10);
    assert(numel(tt)==n/10 && max(abs(tt-(0:n/10-1)'/50))<1e-7)
    assert(nnz(margin(:,1)<=0)==str2double(row(5)) && nnz(margin(:,2)<=0)==str2double(row(6)))
    h=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1180 3120],...
        'Name',sprintf('三机柔性 SIL  %02d  %s  %s',id,row(2),row(3)),'NumberTitle','off',...
        'PaperPositionMode','auto','InvertHardcopy','off');
    endFig=onCleanup(@() close(h));
    textline=@(pos,txt,sz,color,weight) annotation(h,'textbox',pos,'String',txt,...
        'Interpreter','none','FontName',font,'FontSize',sz,'Color',color,...
        'FontWeight',weight,'VerticalAlignment','middle','EdgeColor','none','Margin',0);
    textline([.055 .954 .93 .035],sprintf('三机柔性 SIL    /    %02d     %s      %s       %g s',id,row(2),row(3),T),18,dark,'bold');
    textline([.055 .931 .93 .025],row(7),11,dark,'normal');
    textline([.055 .91 .93 .022],row(8),10,dark,'normal');
    tags={'━  A 机 / 整机滚转','━  B 机','━  C 机','- -  姿态指令'};
    for b=1:4
        textline([.088+.222*(b-1) .881 .22 .024],tags{b},11,colors(b,:),'bold');
    end
    count=16;
    in=readmatrix(fullfile(d,'schedule.csv'),'NumHeaderLines',1);
    assert(isequal(in(:,1),t));
    extra=[29 32 8 11 14 26];
    extraTitles={'角速度目标 q (°/s)','控制器滤波 q (°/s)','目标角加速度 (°/s²)','反馈角加速度 (°/s²)','限制前的修正增量 (°)','升降舵命令 (°)'};
    if row(3)=="pid"
        extra=[29 32 11 26];
        extraTitles={extraTitles{1},extraTitles{2},extraTitles{4},'PID 归一化输出的等效舵角 (°)'};
        count=14;
    end
    tiles=.84/count;
    for b=1:count
        u=h;
        ax=axes('Parent',u,'Position',[.091 .03+tiles*(count-b)+.014 .877 tiles-.030],...
            'NextPlot','add','Box','off','XLim',[0 T],'YGrid','on','XGrid','on',...
            'GridAlpha',.20,'GridColor',[.4 .51 .58],'FontSize',10,...
            'FontName',font,'XColor',dark,'YColor',dark,'ColorOrder',colors);
        if b>10
            k=extra(b-10);
            plot(ax,t,in(:,k:k+2),'LineWidth',.92);
            name=[extraTitles{b-10} '    /    500 Hz'];
        elseif b==5
            plot(ax,tt,phi,'Color',abc(1,:),'LineWidth',1.3);
            plot(ax,tt,cmd,'--','Color',dark,'LineWidth',1.1);
            name='整机滚转角 (°)    /    50 Hz';
        elseif b==1
            plot(ax,ts,a,'LineWidth',1.0);
            plot(ax,tt,thetaRef,'--','Color',dark,'LineWidth',1.1);
            name=['三机俯仰角 (°)    /    ',rate,' Hz    ·    指令 50 Hz'];
        elseif b==7
            plot(ax,t,p,'LineWidth',.95);
            name='三机滚转角速度 p (°/s)    /    500 Hz';
        elseif b==2
            plot(ax,ts,q,'LineWidth',.95);
            name=['三机俯仰角速度 q (°/s)    /    ',rate,' Hz'];
        elseif b==4
            plot(ax,ts,air,'LineWidth',1.15);
            name=['三机空速 (m/s)    /    ',rate,' Hz'];
        elseif b==6
            plot(ax,tt,segments(:,2:3),'LineWidth',1.25);
            plot(ax,tt,segments(:,4),'--','Color',abc(1,:),'LineWidth',1.2);
            plot(ax,tt,segments(:,5),'--','Color',abc(2,:),'LineWidth',1.2);
            name='分段滚转角速度 (°/s)    /    蓝 BA、橙 AC，实线目标、虚线反馈    /    50 Hz';
        elseif b==9
            plot(ax,t,da(:,[2 4 6]),'LineWidth',1.05);
            name='三机左副翼相对初始配平角 (°)    /    500 Hz';
        elseif b==8
            plot(ax,t,da(:,[3 5 7]),'LineWidth',1.05);
            name='三机右副翼相对初始配平角 (°)    /    500 Hz';
        elseif b==10
            plot(ax,t,margin(:,1),'Color',abc(1,:),'LineWidth',1);
            plot(ax,t,margin(:,2),'Color',abc(2,:),'LineWidth',1);
            name='PWM 端点余量 (μs)    /    500 Hz    ·    蓝色为副翼，橙色为升降舵，零表示触限';
            yl=ylim(ax); ylim(ax,[-.035*yl(2) yl(2)]);
        else
            plot(ax,t,e,'LineWidth',.95);
            name='升降舵实际角度相对初始配平的变化 (°)    /    500 Hz';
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

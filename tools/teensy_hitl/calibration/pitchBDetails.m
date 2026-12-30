function pitchBDetails(base)
% Retain native times for the roll/pitch oscillation and PID term plots.
if nargin<1, base=pwd; end
dst=fullfile(base,'overview');
if ~isfolder(dst), mkdir(dst); end
txt=[.06 .21 .31];
abc=[.05 .34 .64; .82 .28 .09; .02 .53 .43];
name=["pid7_b01","pid7_b1","pid9_b01","pid9_b1"];
tag=["PID7    B = 0.1","PID7    B = 1","PID9    B = 0.1","PID9    B = 1"];
for kind=1:2
    h=figure('Visible','off','Color','w','Units','pixels','Position',[35 35 1340 850],...
        'PaperPositionMode','auto','InvertHardcopy','off');
    finish=onCleanup(@() close(h));
    if kind==1
        titleText='PID7   /   升速时的滚转与俯仰振荡     ·     29.0–29.8 s';
        subtitle='蓝色 A 机，橙色 B 机，绿色 C 机。两侧 p 反相，右列俯仰角速度 q 以约 13.4 Hz 为主，两侧 q 几乎重合。';
        prefix='modes'; num=3; lim=[29 29.8]; count=2;
    else
        titleText='俯仰角速度内环   /   A 机各项输出     ·     全程 42 s';
        subtitle='蓝色为比例，橙色为反推的积分，绿色为前馈。三项均采用控制器输出单位。日志 50 Hz，各行纵轴量程不同。';
        prefix='terms'; num=2; lim=[0 42]; count=4;
    end
    put=@(pos,label,sz,c,b) annotation(h,'textbox',pos,'String',label,'FontName','Microsoft YaHei',...
        'FontSize',sz,'FontWeight',b,'Color',c,'VerticalAlignment','middle','EdgeColor','none','Margin',0,'Interpreter','none');
    put([.05 .937 .94 .048],titleText,19,txt,'bold');
    put([.05 .888 .94 .048],subtitle,12,txt,'normal');
    for k=1:count
        path=fullfile(base,'records','speed',name(k));
        if kind==1
            a=readmatrix(fullfile(path,'response.csv'),'NumHeaderLines',1);
            values={a(:,5:7),a(:,8:10),a(:,2:4)};
            ys={'滚转角速度 p (°/s)','俯仰角速度 q (°/s)','俯仰角 (°)'};
            bounds={[-410 410],[-420 420],[-3 9]};
            rows=1:3;
        else
            a=readmatrix(fullfile(path,'terms.csv'),'NumHeaderLines',1);
            values={a(:,2:4)};ys={'P、I、FF'};
            if k<=2, bounds={[-1.72 1.72]}; else, bounds={[-.10 .10]}; end
            rows=ceil(k/2);
        end
        x0=.071+.49*mod(k-1,2);
        for j=1:numel(rows)
            ax=axes('Parent',h,'Position',[x0 .075+(.81/num)*(num-rows(j)) .398 .81/num-.089],...
                'NextPlot','add','Box','off','XLim',lim,'YGrid','on','XGrid','on','GridAlpha',.2,...
                'FontName','Microsoft YaHei','FontSize',10,'XColor',txt,'YColor',txt,'ColorOrder',abc);
            used=a(:,1)>=lim(1)&a(:,1)<=lim(2);
            yy=values{j}(used,:);
            assert(all(yy(:)>bounds{j}(1) & yy(:)<bounds{j}(2)));
            plot(ax,a(used,1),yy,'LineWidth',1.35);
            ylim(ax,bounds{j});
            title(ax,tag(k)+"     "+ys{j},'FontSize',12,'Color',txt,'Interpreter','none');
            ax.TitleHorizontalAlignment='left';
            if rows(j)==num, xlabel(ax,'仿真时间 (s)'); end
        end
    end
    savefig(h,fullfile(dst,[prefix '.fig']));
    print(h,fullfile(dst,[prefix '.png']),'-dpng','-r130');
    clear finish
end
end

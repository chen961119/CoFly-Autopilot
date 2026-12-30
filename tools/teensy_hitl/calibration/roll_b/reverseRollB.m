function reverseRollB(base)
% Native samples, same axes across each pair. No resampling.
if nargin<1,base=pwd;end
out=fullfile(base,'overview'); if ~isfolder(out),mkdir(out);end
tag=["pid7_b1","pid7_r1","pid9_b1","pid9_r1"];
navy=[.07 .20 .30];clr=[.06 .35 .65;.83 .24 .06];
fig=figure('Visible','off','Units','pixels','Position',[55 55 1300 1040],...
    'PaperPositionMode','auto','Color','w','InvertHardcopy','off');
finish=onCleanup(@() close(fig));
textline=@(pos,txt,sz,c) annotation(fig,'textbox',pos,'String',txt,'FontName','Microsoft YaHei',...
    'Interpreter','none','FontSize',sz,'Color',c,'FontWeight','bold','VerticalAlignment','middle','EdgeColor','none','Margin',0);
textline([.05 .94 .93 .048],'±8° 指令反向   /   5 s 前后，目标角速度、舵令和实际偏角',19,navy);
textline([.05 .90 .93 .04],'三机俯仰参数一致    ·    左右列同量程    ·    上两行 50 Hz 记录，下两行 500 Hz 记录',12,navy);
xlimlist=[4.9 6.2;4.98 5.24;4.98 5.16;4.98 5.24];
ylimlist=[-10 10;-160 10;-5 165;-1 26];
titles=["整机滚转角 (°)    灰色虚线为实际解码角度指令","BA 段目标角速度 (°/s)",...
        "三机副翼 PWM 最小余量 (μs)    零表示指令触限","C 机右副翼相对初始配平角 (°)"];
for col=1:2
    left=.071+.49*(col-1);
    control=["0.07","0.10"];
    textline([left .85 .12 .04],"PID"+string(5+col*2),15,navy);
    textline([left+.115 .85 .16 .04],"━  B = "+control(col),13,clr(1,:));
    textline([left+.30 .85 .12 .04],"━  B = 1",13,clr(2,:));
    for j=1:4
        ax=axes('Parent',fig,'Position',[left .064+.199*(4-j) .397 .132],...
            'NextPlot','add','Box','off','XLim',xlimlist(j,:),'YLim',ylimlist(j,:),'YGrid','on','XGrid','on',...
            'GridAlpha',.2,'FontName','Microsoft YaHei','FontSize',10,'XColor',navy,'YColor',navy);
        for m=1:2
            folder=fullfile(base,'records','challenge',tag(2*(col-1)+m));
            files=["tracking","segments","response","aileron"]; cols=[3 2 13 7];
            table=readmatrix(fullfile(folder,files(j)+".csv"),'NumHeaderLines',1);
            used=table(:,1)>=xlimlist(j,1)&table(:,1)<=xlimlist(j,2);
            x=table(used,1);y=table(used,cols(j));
            assert(all(y>ylimlist(j,1)&y<ylimlist(j,2)));
            if j==1 && m==1
                stairs(ax,x,table(used,2),'--','Color',[.34 .39 .43],'LineWidth',1.15);
            end
            if j==3
                stairs(ax,x,y,'Color',clr(m,:),'LineWidth',1.5);
                plot(ax,x(y<=0),y(y<=0),'.','Color',clr(m,:),'MarkerSize',10);
            else
                plot(ax,x,y,'Color',clr(m,:),'LineWidth',1.5);
            end
        end
        title(ax,titles(j),'FontSize',12,'Color',navy,'Interpreter','none');
        ax.TitleHorizontalAlignment='left';
        if j==4,xlabel(ax,'仿真时间 (s)');end
    end
end
savefig(fig,fullfile(out,'reverse.fig'));
print(fig,fullfile(out,'reverse.png'),'-dpng','-r135');
end

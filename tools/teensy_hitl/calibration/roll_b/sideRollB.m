function sideRollB(base)
if nargin==0,base=pwd;end
fig=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1300 940],...
    'PaperPositionMode','auto','InvertHardcopy','off');
finish=onCleanup(@() close(fig));
navy=[.07 .20 .30];cl=[.08 .36 .68;.86 .26 .07];
put=@(y,txt,sz) annotation(fig,'textbox',[.05 y .92 .05],'String',txt,'FontName','Microsoft YaHei','FontWeight','bold',...
    'Color',navy,'FontSize',sz,'Interpreter','none','EdgeColor','none','Margin',0);
put(.937,'20 m/s 以内定姿   /   两侧飞机滚转角速度 p (°/s)',19)
put(.886,'蓝色为 B 机，橙色为 C 机。前两行保留全程，末行放大 28～29 s。所有子图共用纵轴量程。',12)
for col=1:2
    pid=["PID7","PID9"]; weight=["0.07","0.10"];
    for j=1:3
        suffix='_r1';range=[0 42];b="1";
        if j==1,suffix='_b1';b=weight(col);end
        if j==3,range=[28 29];end
        file=fullfile(base,'records','speed20',lower(pid(col))+suffix,'response.csv');
        a=readmatrix(file,'NumHeaderLines',1);
        ok=a(:,1)>=range(1)&a(:,1)<=range(2);
        ax=axes('Parent',fig,'Position',[.067+.49*(col-1) .078+.273*(3-j) .41 .195],...
            'NextPlot','add','Box','off','XLim',range,'YLim',[-3 3],'YGrid','on','XGrid','on',...
            'GridAlpha',.22,'FontName','Microsoft YaHei','FontSize',10,'XColor',navy,'YColor',navy,'ColorOrder',cl);
        plot(ax,a(ok,1),a(ok,6:7),'LineWidth',1.1);
        title(ax,pid(col)+"    B_loop_roll = "+b,'Interpreter','none','FontSize',12,'Color',navy);
        ax.TitleHorizontalAlignment='left';
        if j==3,xlabel(ax,'仿真时间 (s)');end
    end
end
savefig(fig,fullfile(base,'overview','sides.fig'));
print(fig,fullfile(base,'overview','sides.png'),'-dpng','-r135');
end

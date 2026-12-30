function dwellPitchCompare(base)
% Unfiltered q and pitch at near-maximum airspeed; all boards per controller.
if nargin<1,base=pwd;end
out=fullfile(base,'overview');if ~isfolder(out),mkdir(out);end
fig=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1430 990],...
    'PaperPositionMode','auto','InvertHardcopy','off');
finish=onCleanup(@() close(fig));
names=["current","pitch7","pitch9"];titleText=["当前俯仰","原 PID7 俯仰","原 PID9 俯仰"];
dark=[.06 .18 .26];abc=[.09 .35 .72;.77 .23 .11;.00 .49 .39];font='Microsoft YaHei';
label=@(x,y,txt,sz,c) annotation(fig,'textbox',[x y .7 .039],'String',txt,'FontName',font,...
    'FontWeight','bold','Color',c,'FontSize',sz,'Interpreter','none','EdgeColor','none','Margin',0);
label(.045,.94,'接近 20 m/s 的俯仰保持    /    18～30 s 驻留',18,dark);
label(.045,.886,'本图每列为一种俯仰方案，颜色区分三架飞机。下排展开驻留最后 1 s。',12,dark);
for j=1:3
    label(.74+.085*(j-1),.886,sprintf('━ %c 机',64+j),12,abc(j,:));
    folder=fullfile(base,'records','speed20',names(j));
    r=readmatrix(fullfile(folder,'response.csv'),'NumHeaderLines',1);
    tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
    left=.06+.322*(j-1);
    label(left,.824,titleText(j),14,dark);
    for k=1:3
        span=[18 30];if k==3,span=[29 30];end
        ax=axes('Parent',fig,'Position',[left .08+.26*(3-k) .271 .18],...
           'NextPlot','add','Box','off','XLim',span,'YGrid','on','XGrid','on',...
           'GridAlpha',.22,'GridColor',[.4 .51 .58],'FontSize',10,'FontName',font,'XColor',dark,'YColor',dark,'ColorOrder',abc);
        u=r(:,1)>=span(1) & r(:,1)<span(2);
        if k==1
            plot(ax,r(u,1),r(u,2:4),'LineWidth',1.1);
            z=tr(:,1)>=18 & tr(:,1)<30;
            plot(ax,tr(z,1),tr(z,4),'--','Color',dark,'LineWidth',1);
            sub='俯仰角 (°)   /   虚线为目标';ylim(ax,[2.83 3.07]);
        else
            plot(ax,r(u,1),r(u,8:10),'LineWidth',1.05);
            sub='俯仰角速度 q (°/s)';ylim(ax,[-.82 .82]);
            if k==3,xlabel(ax,'仿真时间 (s)');end
        end
        title(ax,sub,'FontSize',11,'Color',dark);ax.TitleHorizontalAlignment='left';
    end
end
file=fullfile(out,'dwell');
savefig(fig,[file '.fig']);print(fig,[file '.png'],'-dpng','-r115');
end

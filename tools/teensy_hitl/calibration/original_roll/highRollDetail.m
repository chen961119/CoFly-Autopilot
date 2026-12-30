function highRollDetail(base)
% Compare two high-airspeed manoeuvre windows, using every board sample.
if nargin<1,base=pwd;end
out=fullfile(base,'overview');if ~isfolder(out),mkdir(out);end
fig=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1340 1100],...
    'PaperPositionMode','auto','InvertHardcopy','off');
finish=onCleanup(@() close(fig));
names=["roll20","speed20"];tag=["高速滚转回零后","零滚转升速驻留"];
dark=[.06 .18 .26];abc=[.09 .35 .72;.77 .23 .11;.00 .49 .39];font='Microsoft YaHei';
label=@(x,y,txt,sz,c) annotation(fig,'textbox',[x y .7 .039],'String',txt,'FontName',font,...
    'FontWeight','bold','Color',c,'FontSize',sz,'Interpreter','none','EdgeColor','none','Margin',0);
label(.045,.946,'原分段滚转    /    高速时三机的角速度波动',18,dark);
label(.045,.90,'左列在 24 s 收回滚转指令，右列在 30 s 收油。下两行用相同量程对比 28～30 s。',12,dark);
for j=1:3
    label(.74+.085*(j-1),.90,sprintf('━ %c 机',64+j),12,abc(j,:));
end
for j=1:2
    folder=fullfile(base,'records',names(j),'original');
    r=readmatrix(fullfile(folder,'response.csv'),'NumHeaderLines',1);
    left=.068+.488*(j-1);
    label(left,.847,tag(j),14,dark);
    for k=1:4
        span=[18 30];if k>=3,span=[28 30];end
        ax=axes('Parent',fig,'Position',[left .066+.2*(4-k) .406 .135],...
           'NextPlot','add','Box','off','XLim',span,'YGrid','on','XGrid','on',...
           'GridAlpha',.22,'GridColor',[.4 .51 .58],'FontSize',10,'FontName',font,'XColor',dark,'YColor',dark,'ColorOrder',abc);
        u=r(:,1)>=span(1) & r(:,1)<span(2);
        if k==1
            e=readmatrix(fullfile(folder,'elevator.csv'),'NumHeaderLines',1);
            plot(ax,r(u,1),e(u,8:10),'LineWidth',1.15);ylim(ax,[19 20]);sub='三机空速 (m/s)';
        elseif k==4
            plot(ax,r(u,1),r(u,8:10),'LineWidth',1.05);sub='俯仰角速度 q (°/s)';ylim(ax,[-1.5 1.5]);
            assert(max(abs(r(u,8:10)),[],'all')<1.5);
            xlabel(ax,'仿真时间 (s)');
        else
            plot(ax,r(u,1),r(u,5:7),'LineWidth',1.05);
            sub='滚转角速度 p (°/s)';
            if k==3
                assert(max(abs(r(u,5:7)),[],'all')<1.5);
                ylim(ax,[-1.5 1.5]);
            end
        end
        title(ax,sub,'FontSize',11,'Color',dark);ax.TitleHorizontalAlignment='left';
    end
end
file=fullfile(out,'high');
savefig(fig,[file '.fig']);print(fig,[file '.png'],'-dpng','-r115');
end

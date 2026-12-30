function detailPitchCompare(base)
% Plot decoded command and raw A-board data at both test speeds.
if nargin==0,base=pwd;end
out=fullfile(base,'overview'); if ~isfolder(out),mkdir(out);end
scheme=["current","pitch7","pitch9"];sc=["pitchOnly","pitchHigh"];start=[6,20];
topline=["定油门    /    抬头前约 15 m/s","升速后    /    抬头前约 19.5 m/s"];
fig=figure('Visible','off','Color','w','Units','pixels','Position',[50 50 1390 1030],...
    'PaperPositionMode','auto','InvertHardcopy','off');
finish=onCleanup(@() close(fig));
dark=[.06 .18 .26];col=[13 82 173;217 81 17;8 132 98]/255;
font='Microsoft YaHei';
label=@(x,y,txt,sz,c) annotation(fig,'textbox',[x y .45 .036],'String',txt,'FontName',font,...
    'FontWeight','bold','Color',c,'FontSize',sz,'Interpreter','none','EdgeColor','none','Margin',0);
label(.047,.95,'A 机俯仰阶跃    /    两种空速下的同一条指令',18,dark);
label(.61,.947,'固定分段滚转 PID9    ·    两轴 B_loop = 1',13,dark);
tags={'━  当前俯仰','━  原 PID7 俯仰','━  原 PID9 俯仰','- -  实际解码指令'};
for k=1:4
    c=dark;if k<=3,c=col(k,:);end
    label(.075+.232*(k-1),.9,tags{k},12,c);
end
subtitles={'俯仰角 (°)   /   机动与回落','俯仰角 (°)   /   抬头前后 1.4 s','俯仰角速度 q (°/s)   /   抬头前后 1.4 s'};
for j=1:2
    t0=start(j); left=.066+.487*(j-1);
    label(left,.855,topline(j),14,dark);
    for k=1:3
        if k==1,span=t0+[-1.2 6];else,span=t0+[-.2 1.2];end
        ax=axes('Parent',fig,'Position',[left .083+.27*(3-k) .413 .189],...
           'NextPlot','add','Box','off','XLim',span,'YGrid','on','XGrid','on',...
           'GridAlpha',.22,'GridColor',[.4 .51 .58],'FontSize',11,'FontName',font,'XColor',dark,'YColor',dark);
        for idx=1:3
            folder=fullfile(base,'records',sc(j),scheme(idx));
            x=readmatrix(fullfile(folder,'response.csv'),'NumHeaderLines',1);
            tr=readmatrix(fullfile(folder,'tracking.csv'),'NumHeaderLines',1);
            if k==3,ix=8;else,ix=2;end
            mask=x(:,1)>=span(1) & x(:,1)<=span(2);
            plot(ax,x(mask,1),x(mask,ix),'Color',col(idx,:),'LineWidth',1.65);
        end
        if k<3
            mask=tr(:,1)>=span(1) & tr(:,1)<=span(2);
            plot(ax,tr(mask,1),tr(mask,4),'--','Color',dark,'LineWidth',1.2);
            ylim(ax,[2.46 5.05]);
        else
            ylim(ax,[-4 19]);
            xlabel(ax,'仿真时间 (s)','FontName',font,'FontSize',11);
        end
        title(ax,subtitles{k},'FontSize',11,'Color',dark);
        ax.TitleHorizontalAlignment='left';
    end
end
file=fullfile(out,'detail');
savefig(fig,[file '.fig']);print(fig,[file '.png'],'-dpng','-r115');
end

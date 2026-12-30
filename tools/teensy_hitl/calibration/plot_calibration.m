% Run this file in MATLAB after validate.py. Uses only the output CSVs.
plotCalibration(fullfile(fileparts(fileparts(mfilename('fullpath'))),'runs','bailuyuan_fit'))
function plotCalibration(root)
T=readtable(fullfile(root,'windows.csv'),'TextType','string');
font='Microsoft YaHei';
fig=figure('Visible','off','Color','w','Position',[20 20 1080 910]);
cleanup=onCleanup(@()close(fig));
tl=tiledlayout(fig,3,1,'TileSpacing','loose','Padding','compact');
blue=[0 .40 .57];grey=[.40 .45 .5];amber=[.78 .36 .09];deep=[.05 .16 .25];
title(tl,'白鹿原柔性三机   |   0.22 秒内的平均俯仰角速度变化量','FontName',font,'FontSize',17,'Color',deep);
for j=1:3
    ax=nexttile(tl);
    hold(ax,'on')
    if j==1
        keys="hold20";
        txt='11 月 20 日   ·   第二次手动段，44 个留出窗';
        limits=[569.6 579.6];
    elseif j==2
        keys=["hold12a" "hold12b" "hold12c"];
        txt='11 月 12 日   ·   跨日复核，105 个留出窗';
        limits=[186.8 211.2];
    else
        keys="train20";
        txt='11 月 20 日   ·   第一次手动段，33 个拟合窗';
        limits=[534.9 542.5];
    end
    for key=keys
        y=T(T.window==key,:);
        t=y.start_s;
        a=plot(t,y.original,'-','Color',amber,'LineWidth',1.35);
        b=plot(t,y.measured,'o-','Color',deep,'LineWidth',1.25,'MarkerSize',3.0,'MarkerFaceColor','w');
        c=plot(t,y.candidate,'--','Color',blue,'LineWidth',2.0);
    end
    set(ax,'FontName',font,'FontSize',11,'XColor',deep,'YColor',deep,'GridAlpha',.12)
    xlim(limits)
    grid on
    title(txt,'FontName',font,'FontSize',13,'Color',deep)
    ylabel('Δq  (rad/s)')
    xlabel('日志时间，按窗口起点标记 (s)')
    if j==1
        lg=legend([b a c],{'实测低频分量','原模型','校正候选'},'Orientation','horizontal','Location','northeast');
        set(lg,'FontName',font,'Box','off');
    end
end
exportgraphics(fig, fullfile(root,'comparison.png'),'Resolution',135);
end

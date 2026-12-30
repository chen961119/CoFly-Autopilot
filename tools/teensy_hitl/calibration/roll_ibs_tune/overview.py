from figures import *
scs=['low','challenge','high']
primary=['pid','base','c24','shaped']
def panel():
    fig,axs=plt.subplots(3,1,figsize=(12.2,9.6))
    for j,sc in enumerate(scs):
        ax=axs[j]
        for i,tag in enumerate(primary):
            tr,x,a,e=traces(sc,tag)
            t=tr[:,0]
            if i==0:ax.plot(t,tr[:,1],color=black,ls='--',lw=1.25)
            ax.plot(t,tr[:,2],c=colors[i],lw=[1.8,1.6,2.2,1.35][i],ls=['-','--','-',':'][i])
        style(ax,'等效滚转角  (°)',len(t)/50)
        ax.set_title(['01   低速     0 → +5° → −5° → 0','02   滚俯联动     0 → +8° → −8° → 0','03   高速     先加速 18 s，再做 ±5° 反向阶跃'][j],loc='left',fontsize=11.5,pad=6,color=black)
    axs[-1].set_xlabel('时间  (s)')
    top(fig,'三机柔性模型    /    滚转指令与响应','分段 PID 外环 P = 7.5。原反步法 k2 = 6。新指令模型将角加速度参数从 6 降至 4.5 rad/s²，滤波时间从 140 缩到 115 ms。',
        legend(['实际指令']+[label(k) for k in primary],[black]+colors),.828)
    fig.subplots_adjust(hspace=.42,bottom=.068)
    save(fig,'overview.png')
def allocation():
    fig,axs=plt.subplots(4,3,figsize=(16,11.5),sharex='col',sharey='row')
    for i,sc in enumerate(scs):
        tr,x,a,e=traces(sc,'c24')
        tr2,x2,a2,e2=traces(sc,'two24')
        axs[0,i].set_title(titles[sc],fontsize=12)
        axs[0,i].plot(tr[:,0],tr[:,1],c=black,ls='--',lw=1.1)
        for j,(tt,xx,cc) in enumerate([(tr,x,blue),(tr2,x2,orange)]):
            st=['-','--'][j]
            axs[0,i].plot(tt[:,0],tt[:,2],c=cc,ls=st,lw=1.6)
            axs[2,i].plot(xx[:,0],xx[:,1],c=cc,ls=st,lw=1.15)
            y=arr(W/sc/['c24','two24'][j],'ibs')
            axs[3,i].plot(tt[:,0],y[:,15],c=cc,ls=st,lw=1.1)
        axs[1,i].plot(tr[:,0],tr2[:,2]-tr[:,2],c=purple,lw=1)
        for k,txt in enumerate(['等效滚转角  (°)','两外机 − 三机  (°)','A 机俯仰角  (°)','A 机 IBS 指令  (°)']):
            style(axs[k,i],txt if i==0 else '',len(tr)/50)
        axs[3,i].set_xlabel('时间  (s)')
    top(fig,'仅用两外机与三机零和分配    /    全时程','固定 k2 = 24 和原指令模型。第二行放大两条滚转曲线的差值，末行显示中机的滚转支路，未包含其他混控。',
        legend(['滚转指令','三机零和','仅 B、C','滚转角之差'],[black,blue,orange,purple]),.86)
    fig.subplots_adjust(wspace=.08,bottom=.07)
    save(fig,'allocation.png')
def ringing():
    tags=['pid','base','c24','shaped','two24']
    fig,axs=plt.subplots(len(tags),2,figsize=(15,13),sharex=True,sharey='col')
    for j,tag in enumerate(tags):
        tr,x,a,e=traces('high',tag)
        t=x[:,0];sel=(t>=28)
        for side in range(2):
            ax=axs[j,side]
            for b,c in enumerate([blue,teal,orange]):
                ax.plot(t[sel],x[sel,4+3*side+b],c=c,lw=1,ls=['-','--','-.'][b])
            ax.set_xlim(28,30)
            if not side:ax.set_ylabel(label(tag),fontsize=9)
    for i,title in enumerate(['各机滚转角速度 p  (°/s)','各机俯仰角速度 q  (°/s)']):
        axs[0,i].set_title(title,fontsize=12)
        axs[-1,i].set_xlabel('时间  (s)')
    top(fig,'高速回中后   /   最后 2 秒的角速度','500 Hz 原始数据。两列分别在所有方案内共用纵轴范围，保留各机波动的真实相位。',legend(['A 中机','B 左机','C 右机'],[blue,teal,orange]),.88)
    fig.subplots_adjust(bottom=.055,wspace=.10,hspace=.21)
    save(fig,'high/tail.png')
if __name__=='__main__':
    panel()
    for sc in scs+['screen']:
        compare(sc,primary)
        compare(sc,['pid','base','c24','q32s'],'gains')
        if (W/sc/'two24/complete.txt').exists():
            compare(sc,['c24','two24'],'allocation')
    if (W/'high/two24/complete.txt').exists():ringing();allocation()

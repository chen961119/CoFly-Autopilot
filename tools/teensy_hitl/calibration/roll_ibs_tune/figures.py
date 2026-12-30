"""Full time histories from the native-rate logs, no decimation."""
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib import font_manager as fm
from metrics import *
import sys
for font in Path('C:/Windows/Fonts').glob('msyh*.ttc'):fm.fontManager.addfont(str(font))
mpl.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10.2,
'axes.facecolor':'#ffffff','text.color':'#152e48','axes.labelcolor':'#203a51','axes.edgecolor':'#ced8df',
'axes.spines.top':False,'axes.spines.right':False,'xtick.color':'#44596a','ytick.color':'#44596a',
'grid.color':'#e3eaf0','grid.linewidth':.7,'axes.grid':True,'axes.axisbelow':True,
'path.simplify':False,'agg.path.chunksize':0})
titles={'low':'低速滚转','challenge':'滚转与俯仰联动','high':'高速滚转','screen':'整定阶跃'}
names={'pid':'分段 PID','base':'原反步法','q32s':'反步法 k₂ = 32','c24':'反步法 k₂ = 24','two32':'两外机 k₂ = 32','two24':'两外机 k₂ = 24','two':'原反步法 · 两外机'}
blue='#2365b6';teal='#008775';orange='#d57622';purple='#8c4599';black='#263c51'
colors=[blue,orange,teal,purple,'#b43d57']
def label(tag):return 'k2 = 24 · 新指令模型' if tag=='shaped' else names.get(tag,tag).replace('₂','2')
def traces(sc,tag):
    p=W/sc/tag
    return [arr(p,x) for x in ['tracking','response','aileron','elevator']]
def style(ax,unit,lim):
    ax.set_ylabel(unit,fontsize=10.5)
    ax.set_xlim(0,lim)
    ax.margins(y=.16)
def top(fig,t,sub,legend,ratio=.93):
    fig.suptitle(t,x=.078,y=.988,ha='left',fontsize=17,fontweight='bold')
    fig.text(.078,.988-(1-ratio)*.35,sub,fontsize=10.5,color='#506378',va='top')
    fig.legend(handles=legend,loc='upper left',bbox_to_anchor=(.07,.988-(1-ratio)*.61),ncol=6,frameon=False,handlelength=2.9,borderaxespad=0)
    fig.subplots_adjust(left=.085,bottom=.046,right=.974,top=ratio,hspace=.27,wspace=.24)
def legend(names,colors):
    return [Line2D([0],[0],c=c,lw=2.1,label=a) for c,a in zip(colors,names)]
def save(fig,name):
    f=O/'plots'/name;f.parent.mkdir(exist_ok=True,parents=True)
    fig.savefig(f,dpi=140,facecolor='white')
    plt.close(fig)
def full(sc,tag):
    tr,x,a,e=traces(sc,tag);t=tr[:,0];ti=x[:,0];T=ti.size/500
    fig,axes=plt.subplots(8,2,figsize=(16,18),sharex=True)
    cs=[blue,teal,orange]
    def three(ax,v,unit):
        for j,c in enumerate(cs):ax.plot(ti,v[:,j],color=c,lw=1.03,ls=['-','--','-.'][j])
        style(ax,unit,T)
    for m,ref in enumerate([1,3]):
        axes[0,m].plot(t,tr[:,ref],c=black,lw=1.4,ls='--')
    three(axes[0,0],a[:,13:16],'滚转角  (°)')
    three(axes[0,1],x[:,1:4],'俯仰角  (°)')
    three(axes[1,0],x[:,4:7],'滚转角速度  (°/s)')
    three(axes[1,1],x[:,7:10],'俯仰角速度  (°/s)')
    three(axes[2,0],e[:,7:10],'空速  (m/s)')
    axes[2,1].plot(ti,x[:,11],c=purple,lw=1.1);style(axes[2,1],'(pB − pC)/4  (°/s)',T)
    for j,b in enumerate('ABC'):
        for k in range(2):
            ax=axes[3+j,k]
            for l in range(2):ax.plot(ti,a[:,1+2*j+l+6*k],c=[blue,orange][l],lw=1.05,ls=['-','--'][l])
            style(ax,b+['  副翼实偏  (°)','  副翼 PWM  (μs)'][k],T)
    three(axes[6,0],e[:,1:4],'升降舵实偏  (°)')
    three(axes[6,1],e[:,4:7],'升降舵 PWM  (μs)')
    axes[7,0].plot(t,tr[:,1],c=black,lw=1.15,ls='--')
    axes[7,0].plot(t,tr[:,2],c=teal,lw=1.35)
    style(axes[7,0],'等效滚转角  (°)',T)
    for i,c in enumerate([blue,orange]):axes[7,1].plot(ti,x[:,12+i],c=c,lw=1)
    axes[7,1].axhline(0,c='#c74640',ls=':',lw=1.1);style(axes[7,1],'最小 PWM 余量  (μs)',T)
    for ax in axes[-1]:ax.set_xlabel('时间  (s)')
    top(fig,titles[sc]+'   /   '+label(tag)+'    ·    三机全时程',
        '副翼两线为左、右舵面。实偏为相对初始配平的角度。末行右图为六片副翼与三片升降舵距各自 PWM 端点的最小值。',
        legend(['A 中机','B 左机','C 右机','指令','左舵 / 副翼余量','右舵 / 升降舵余量'],cs+[black,blue,orange]),.923)
    save(fig,f'{sc}/{tag}.png')
def detail(sc,tag):
    p=W/sc/tag
    if not (p/'ibs.csv').is_file():return
    data=arr(p,'ibs');t=data[:,0];T=len(t)/50
    tr=arr(p,'tracking')
    fig,axes=plt.subplots(5,2,figsize=(15,11.8),sharex=True)
    for j,seg in enumerate(['BA','AC']):
        for k,units in enumerate(['角度  (°)','角速度  (°/s)','角加速度  (°/s²)']):
            ax=axes[k,j]
            if not k:ax.plot(t,tr[:,1],color='#a2afbb',lw=1,ls=':')
            ax.plot(t,data[:,3+4*k+j],c=blue,ls='--',lw=1.05)
            ax.plot(t,data[:,1+4*k+j],c=teal,lw=1.15)
            style(ax,seg+' '+units,T)
        axes[3,j].plot(t,data[:,13+j],c=purple,lw=1);style(axes[3,j],seg+' 增量  (°/s²)',T)
        for i,c in enumerate([blue,orange,teal]):
            axes[4,j].plot(t,data[:,15+3*j+i],color=c,lw=1.1)
        style(axes[4,j],['IBS 舵角命令  (°)','IBS 舵角估计  (°)'][j],T)
        axes[4,j].set_xlabel('时间  (s)')
    top(fig,titles[sc]+'   /   '+label(tag)+'    ·    两段反步控制器',
        '由主机日志按 50 Hz 绘出。第四行给出分配前的角加速度残差，末行仅为滚转支路的输出与估计。',
        legend(['参考','反馈','角加速度残差','末行 A','末行 B','末行 C'],[blue,teal,purple,blue,orange,teal]),.89)
    save(fig,f'{sc}/{tag}_ibs.png')
def compare(sc,tags,title='compare'):
    fig,axes=plt.subplots(6,1,figsize=(14,13.5),sharex=True,gridspec_kw={'height_ratios':[1.6,1,1,1,1,1]})
    for i,tag in enumerate(tags):
        tr,x,a,e=traces(sc,tag)
        t=tr[:,0];ti=x[:,0];T=len(t)/50
        if not i:
            axes[0].plot(t,tr[:,1],c=black,ls='--',lw=1.3)
            axes[4].plot(t,tr[:,3],c=black,ls='--',lw=1.3)
        for j,(tt,y) in enumerate([(t,tr[:,2]),(ti,x[:,4]),(ti,x[:,11]),(ti,x[:,12]),(ti,x[:,1]),(ti,e[:,7])]):
            axes[j].plot(tt,y,color=colors[i],lw=[1.6,1.4,1.55,1.1,1.1][i],ls=['-','--','-','-.',':'][i])
    axes[3].axhline(0,c='#bd4141',ls=':')
    for ax,unit in zip(axes,['等效滚转角  (°)','A 机 p  (°/s)','(pB − pC)/4  (°/s)','副翼最小余量  (μs)','A 机俯仰角  (°)','A 机空速  (m/s)']):style(ax,unit,T)
    axes[-1].set_xlabel('时间  (s)')
    top(fig,titles[sc]+'    /    '+('两种分配方式' if title=='allocation' else '分段 PID 与增量式反步法'),
        '三机 flexible    ·    500 Hz 闭环，等效滚转角和指令来自 50 Hz 飞控日志    ·    俯仰固定 PID    ·    副翼余量为 0 表示至少一片到达端点',
        legend(['指令']+list(map(label,tags)),[black]+colors),.9)
    save(fig,f'{sc}/{title}.png')
if __name__=='__main__':
    for f in W.glob('*/*/complete.txt'):
        p=f.parent;sc=p.parent.name
        if p.name.endswith('_stock') or (O/'plots'/sc/(p.name+'.png')).exists():continue
        full(sc,p.name);detail(sc,p.name)

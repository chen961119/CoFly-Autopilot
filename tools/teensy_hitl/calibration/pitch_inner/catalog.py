"""Verify and list the conditions of every archived three-board SIL simulation."""
from pathlib import Path
import sys,csv
import numpy as np
import analyze

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'calibration'))
from tuning import read
import audit_sil
import audit_tuning

EVENTS={
'roll_step': '0/0/3/.30  1/5/3/.30  4/-5/3/.30  7/0/3/.30',
'extended': '0/0/3/.30  1/5/3/.30  6/0/3/.30  9/-5/3/.30  14/0/3/.30  17/0/5/.35  21/0/3/.30',
'train': '0/0/3/.30  1/5/3/.30  2.4/5/5/.30  4/-5/5/.30  6/-5/3/.30  7/0/3/.30',
'challenge': '0/0/3/.28  2/8/4/.32  5/-8/4/.32  8/0/3/.28  11/0/6/.37  14/0/3/.30',
'speed': '0/0/3/.25  6/0/3/.32  12/0/3/.42  18/0/3/.52  24/0/3/.60  30/0/3/.24',
'near':'0/0/3/.32  5.1/0/3/.234  15/0/3/.337  18/0/3/.28  25/0/3/.372  27.5/0/3/.323'}
TIMING={'early':(10,10,500),'delay10':(10,10,500),'delay30':(30,10,500),
        'delay10hold':(10,10,50),'delay20hold':(20,20,50)}

def table(bundle,out):
    rows=[]
    def log(mode,task,profile,roll,trial,pid,path,n,va,vb,ail,ele,rerr,perr):
        early=mode=='early'
        folder=ROOT/'plants/flexible/params' if early else bundle/'profiles'/profile
        boards=[read(folder/b/'params.cfg',b) for b in 'ABC']
        def gain(key):
            a=[d[key+':float'] for d in boards]
            return a[0] if len(set(a))==1 else '/'.join(a)
        e,a,h=TIMING[mode]
        if roll==2:
            if early:
                kc,ko,flag=trial
            else:
                ibs=folder/'ibs.txt'
                kc,ko,flag=ibs.read_text().strip().split(',') if ibs.exists() else ('0.20','0.10','0')
        else:
            kc,ko,flag='','','1'
        auto=int(boards[0]['airspeed_control_enabled:int'])
        rows.append(dict(编号=f'{len(rows)+1:02}',场景=task,方案=profile,时序=mode,时长_s=n/500,油门='空速闭环' if auto else '直通',
           Vmin_m_s=round(va,4),Vmax_m_s=round(vb,4),滚转=['等效PID','分段PID','IBS'][roll],
           俯仰=['PID','INDI'][pid],升降舵纯延迟_ms=e,副翼纯延迟_ms=a,舵面更新_Hz=h,升降舵惯性_ms=15,
           姿态周期_ms=2,固定构型角_deg=0,滚转本地差动阻尼='关' if int(float(flag))==0 else '开',
           同相增益=kc,反相增益=ko,副翼舵效10m_s_ABC=('旧 -108.2062/-104.5993/-104.5993' if early else '新 -103.85833/-100.39639/-100.39639') if roll==2 else '',
           滚转PID外环P_A=boards[0]['Kp_roll_angle:float'] if roll!=2 else '',
           滚转PID目标权重_A=boards[0]['B_loop_roll:float'] if roll!=2 else '',
           滚转PID内环P_I_D_FF_A=' / '.join(boards[0][k+'_roll_rate:float'] for k in ['Kp','Ki','Kd','Kff']) if roll!=2 else '',
           俯仰外环P=3 if pid else gain('Kp_pitch_angle'),俯仰PID目标权重='' if pid else gain('B_loop_pitch'),
           俯仰内环P='' if pid else gain('Kp_pitch_rate'),俯仰内环I='' if pid else gain('Ki_pitch_rate'),
           俯仰内环D='' if pid else gain('Kd_pitch_rate'),俯仰内环FF='' if pid else gain('Kff_pitch_rate'),
           INDI_Gqe=gain('indi_pitch_effectiveness') if pid else '',INDI_Kq=gain('indi_pitch_q_gain') if pid else '',
           INDI估计延迟_ms=gain('indi_pitch_servo_delay_ms') if pid else '',INDI命令低通_Hz=gain('indi_pitch_cmd_lpf_fc_hz') if pid else '',
           副翼触限拍=int(ail),升降舵触限拍=int(ele),总拍数=n,滚转RMSE_deg=round(float(rerr),5),
           俯仰RMSE_deg=round(float(perr),5) if perr else '',指令_秒_滚转度_俯仰度_油门=EVENTS[task],
           参数目录=folder.relative_to(bundle).as_posix(),数据文件=path.relative_to(bundle).as_posix()))
    for task in ['roll_step','extended']:
        d=bundle/'records/early'/task
        audit_sil.check(d)
        for i,row in enumerate(csv.DictReader((d/'summary.csv').open())):
            sid=row['session']
            p=d/('motion_'+sid+'.csv')
            v=np.loadtxt(d/('speed_'+sid+'.csv'),delimiter=',',skiprows=1)[:,0]
            log('early',task,'sweep'+str(i),int(row['mode']),[row[k] for k in ('kCommon','kOpposing','localDamping')],
                0,p,len(v)*10,float(min(v)),float(max(v)),row['limitSteps'],row['elevatorSteps'],row['rmse'],'')
    for mode in ('delay10','delay30','delay20hold','delay10hold'):
        src=bundle/'records'/mode
        target=out/mode
        target.mkdir(exist_ok=True,parents=True)
        audit_tuning.summarize(src,target)
        for row in csv.DictReader((target/'summary.csv').open()):
            name=row['label'];task=row['scenario']
            p=src/task/name/'response.csv'
            with p.open() as f:n=sum(1 for line in f)-1
            log(mode,task,name,int(row['roll']),None,int(row['pitch']),p,n,float(row['vMin']),float(row['vMax']),
                row['satA'],row['satE'],row['rollRmse'],row['pitchRmse'])
    analyze.save(out/'conditions.csv',rows)
    print(len(rows),'SIL cases checked.')
    analyze.analyze(bundle,out)

if __name__=='__main__':
    table(ROOT.parents[1],ROOT.parents[1]/'recomputed')

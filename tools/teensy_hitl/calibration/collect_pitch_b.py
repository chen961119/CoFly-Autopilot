"""Collect 16 independent SIL runs and verify their conditions against the parent experiment."""
import csv, os, shutil, sys
from pathlib import Path
from prepare_pitch_b import read
import numpy as np

scenarios=('speed','challenge','train','extended')
cases=[(s,n,b) for s in scenarios for n in ('pid7','pid9') for b in ('b01','b1')]

def getcsv(file):
    with file.open(encoding='utf-8-sig',newline='') as f: return list(csv.DictReader(f))
def writecsv(file,rows):
    file.parent.mkdir(exist_ok=True,parents=True)
    with file.open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]));wr.writeheader();wr.writerows(rows)
def columns(file,keys):
    with file.open(encoding='utf-8-sig') as src:
        head=next(csv.reader(src))
        return np.loadtxt(src,delimiter=',',usecols=[head.index(x) for x in keys],ndmin=2)

def collect(work,base,out):
    baseRows={(r['场景'],r['方案']):r for r in getcsv(base/'tables/conditions.csv')
              if r['方案'] in ('pid7','pid9') and r['时序']=='delay10' and r['场景'] in scenarios}
    assert len(baseRows)==8
    manifest=[];rows=[]
    for i,(scenario,variant,b) in enumerate(cases,1):
        label=f'{variant}_{b}'
        folder=work/scenario/label
        if not (folder/'elevator.csv').is_file():break
        (m,)=getcsv(folder/'metrics.csv')
        assert m['label']==label and m['roll']=='1' and m['pitch']=='0'
        sid=m['session']
        old=baseRows[scenario,variant]
        expected='0.1' if b=='b01' else '1'
        sub=Path('records')/scenario/label
        dst=out/sub
        dst.mkdir(exist_ok=True,parents=True)
        raw=(out/'profiles'/label)
        old_raw=base/old['参数目录']
        run,=folder.glob('sil_*_sid'+sid)
        assert len(list(folder.glob('rt_run_*_sid'+sid+'.mat')))==1
        for board in 'ABC':
            cfg=Path(board)/'params.cfg'
            a=(old_raw/cfg).read_bytes();v=(work/'profiles'/label/cfg).read_bytes()
            before=read(a,board);after=read(v,board)
            assert len(after)==141 and before['B_loop_pitch:float']=='0.1'
            assert {**before,'B_loop_pitch:float':expected}==after
            assert b!='b01' or a==v
            assert after['Kd_pitch_rate:float']=='0'
            assert float(after['i_limit_pitch_rate:float'])==.8
            assert float(after['Kp_pitch_rate:float'])==float(old['俯仰内环P'])
            assert float(after['Ki_pitch_rate:float'])==float(old['俯仰内环I'])
            assert float(after['Kff_pitch_rate:float'])==float(old['俯仰内环FF'])
            (raw/board).mkdir(parents=True,exist_ok=True)
            (raw/cfg).write_bytes(v)
            fields=['current_time','targets.pitch','pitchPidControlOutput.rateTarget','ang_vel_filtered[1]','pitchPidControlOutput.pidOutput','activePitchController']
            x=columns(run/board/'datalog.csv',fields)
            assert len(x)==int(old['总拍数'])//10 and np.all(x[:,-1]==0)
            np.testing.assert_array_equal(x[:,0],np.arange(len(x))*20000)
            np.savetxt(dst/f'loop_{board}.csv',x,delimiter=',',header=','.join(fields),fmt='%.12g',comments='')
        same=[]
        for k in ('tracking.csv','response.csv','elevator.csv','metrics.csv'):
            shutil.copyfile(folder/k,dst/k)
            f=(base/old['数据文件']).parent/k
            if b=='b01' and k!='metrics.csv' and f.is_file():
                assert f.read_bytes()==(dst/k).read_bytes(), (label,k)
                same.append(k)
        idx=f'{i:02d}'
        row=old.copy()
        row.update(编号=idx,方案=label,俯仰PID目标权重=expected,副翼触限拍=m['satA'],升降舵触限拍=m['satE'],
            Vmin_m_s=m['vMin'],Vmax_m_s=m['vMax'],滚转RMSE_deg=m['rollRmse'],俯仰RMSE_deg=m['pitchRmse'],
            参数目录='profiles/'+label,数据文件=(sub/'response.csv').as_posix())
        rows.append(row)
        manifest.append(dict(run=idx,scenario=scenario,profile=label,oldid=old['编号'],session=sid,total_steps=row['总拍数'],
                             identical_to_old='+'.join(same),changed_settings=0 if b=='b01' else 1))
        if b=='b1':
            before=out/rows[-2]['数据文件']
            t0=columns(before.with_name('tracking.csv'),['t','ref','thetaRef'])
            np.testing.assert_array_equal(t0,columns(dst/'tracking.csv',['t','ref','thetaRef']))
    assert len(set(m['session'] for m in manifest))==len(rows)
    if rows:
        writecsv(out/'tables/conditions.csv',rows)
        writecsv(out/'tables/runs.csv',manifest)
    print('Checked',len(rows),'three-board sessions.')
    return rows

if __name__=='__main__':
    collect(*map(Path,sys.argv[1:]))

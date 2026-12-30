"""Assemble the 20 m/s experiment without modifying the archived four-condition comparison."""
from pathlib import Path
import sys
import shutil
import numpy as np
from collect_pitch_b import getcsv, writecsv, columns
from prepare_pitch_b import read

def assemble(work, previous, root):
    assert previous.resolve()!=root.resolve()
    meta=getcsv(previous/'tables/conditions.csv')
    old=getcsv(previous/'tables/runs.csv')
    assert len(meta)==len(old)==16
    new=[]
    for index,row in enumerate(meta):
        tag=row['方案']
        key=row['编号']
        assert key==f'{index+1:02d}'
        assert row['升降舵纯延迟_ms']=='10' and row['舵面更新_Hz']=='500'
        if index<4:
            folder=work/'speed20'/tag
            assert (folder/'elevator.csv').exists(),folder
            m,=getcsv(folder/'metrics.csv')
            assert m['label']==tag and m['roll']=='1' and m['pitch']=='0'
            sid=m['session']
            logs,=folder.glob('sil_*_sid'+sid)
            assert len(list(folder.glob('rt_run_*_sid'+sid+'.mat')))==1
            assert sid not in {r['session'] for r in old}
            row.update(场景='speed20',副翼触限拍=m['satA'],升降舵触限拍=m['satE'],
               Vmin_m_s=m['vMin'],Vmax_m_s=m['vMax'],滚转RMSE_deg=m['rollRmse'],俯仰RMSE_deg=m['pitchRmse'],
               指令_秒_滚转度_俯仰度_油门='0/0/3/.25  6/0/3/.32  12/0/3/.42  16.96/0/3/.36  30/0/3/.24',
               数据文件=f'records/speed20/{tag}/response.csv')
            d=(root/row['数据文件']).parent
            d.mkdir(parents=True,exist_ok=True)
            for k in ('tracking.csv','response.csv','metrics.csv','elevator.csv'):
                shutil.copyfile(folder/k,d/k)
            for board in 'ABC':
                cfg=Path(row['参数目录'])/board/'params.cfg'
                assert (work/cfg).read_bytes()==(previous/cfg).read_bytes()
                (root/cfg).parent.mkdir(parents=True,exist_ok=True)
                shutil.copy2(work/cfg,root/cfg)
                cols=['current_time','targets.pitch','pitchPidControlOutput.rateTarget','ang_vel_filtered[1]','pitchPidControlOutput.pidOutput','activePitchController']
                x=columns(logs/board/'datalog.csv',cols)
                np.testing.assert_array_equal(x[:,0],np.arange(2100)*20000)
                assert np.all(x[:,-1]==0)
                np.savetxt(d/f'loop_{board}.csv',x,delimiter=',',header=','.join(cols),fmt='%.12g',comments='')
            origin='speed20'
        else:
            assert row['场景'] in ('challenge','train','extended')
            path=Path(row['数据文件']).parent
            shutil.copytree(previous/path,root/path,dirs_exist_ok=True)
            (root/'original').mkdir(exist_ok=True,parents=True)
            for ext in ('.png','.fig'):
                f=Path('original')/(key+ext)
                shutil.copy2(previous/f,root/f)
            sid=old[index]['session']
            assert getcsv(root/path/'metrics.csv')[0]['session']==sid
            origin='pitch_B1'
        new.append(dict(run=key,scenario=row['场景'],profile=tag,session=sid,source=origin,total_steps=row['总拍数']))
    assert len({x['session'] for x in new})==16
    writecsv(root/'tables/conditions.csv',meta)
    writecsv(root/'tables/runs.csv',new)

def inspect(root):
    rows=getcsv(root/'tables/conditions.csv')
    assert len(rows)==16
    for variant in ('pid7','pid9'):
        for board in 'ABC':
            before,after=[read((root/'profiles'/(variant+ext)/board/'params.cfg').read_bytes(),board) for ext in ('_b01','_b1')]
            assert len(before)==141 and before['B_loop_pitch:float']=='0.1'
            assert after=={**before,'B_loop_pitch:float':'1'}
    limits=[];dwell=[];commands={}
    for row in rows:
        k=row['编号']; sc=row['场景']
        d=(root/row['数据文件']).parent
        y=columns(d/'response.csv',['ti','theta_1','theta_2','theta_3','p_1','p_2','p_3','q_1','q_2','q_3','air','ail','ele'])
        v=columns(d/'elevator.csv',['speeds_1','speeds_2','speeds_3'])
        np.testing.assert_array_equal(y[:,10],v[:,0])
        assert len(v)==int(row['总拍数']) and np.isfinite(v).all() and v.max()<=20, (k,v.max())
        curr=columns(d/'tracking.csv',['t','ref','thetaRef'])
        np.testing.assert_array_equal(commands.setdefault(sc,curr),curr)
        label=dict(id=k,scenario=sc,profile=row['方案'])
        limits.append(dict(**label,A=v[:,0].max(),B=v[:,1].max(),C=v[:,2].max(),all_m_s=v.max(),min_m_s=v.min(),
                           ail_us=y[:,11].min(),ele_us=y[:,12].min(),sat_ail=(y[:,11]<=0).sum(),sat_ele=(y[:,12]<=0).sum()))
        if sc=='speed20':
            # Compare six independent consecutive 2 s blocks after the throttle transition.
            for start in range(18,30,2):
                sl=slice(start*500,(start+2)*500)
                x=y[sl]; air=v[sl]
                dwell.append(dict(**label,begin_s=start,end_s=start+2,Vmin=air.min(),Vmax=air.max(),Vmean=air.mean(),
                     max_pp_deg=np.ptp(x[:,1:4],axis=0).max(),
                     p_std=x[:,4:7].std(axis=0).max(),q_std=x[:,7:10].std(axis=0).max(),
                     min_ail=x[:,11].min(),min_ele=x[:,12].min()))
    assert len(dwell)==24
    writecsv(root/'tables/limits.csv',limits)
    writecsv(root/'tables/dwell.csv',dwell)
    print('16 records, all boards,',sum(int(x['总拍数']) for x in rows),'time steps, peak airspeed',max(x['all_m_s'] for x in limits))

if __name__=='__main__':
    if len(sys.argv)==4:
        assemble(*map(Path,sys.argv[1:]))
    elif len(sys.argv)!=2:
        raise SystemExit('Usage: python pitch20.py [WORK PREVIOUS] RESULT')
    inspect(Path(sys.argv[-1]))

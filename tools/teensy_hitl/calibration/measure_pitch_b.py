"""Recalculate the tracking errors, PWM limits, oscillation measures and PID terms."""
from collect_pitch_b import Path, np, sys, getcsv, writecsv, read, cases

def spectrum(x,fs=500):
    # Two-second periodic Hann. The grid is zero-padded, not independent spectral resolution.
    n=len(x)
    t=np.arange(n)/fs
    y=x-np.polyval(np.polyfit(t,x,1),t)
    win=np.hanning(n+1)[:-1]
    fft=np.fft.rfft(y*win,n=20*fs)*2/win.sum()
    return fft

def measure(out):
    rows=getcsv(out/'tables/conditions.csv')
    metrics=[]; peak=[]; windows=[]; ratios=[]
    for idx,r in enumerate(rows):
        sc,nm,b=cases[idx]
        if sc=='speed' and r['场景']=='speed20':
            sc='speed20'
        assert r['场景']==sc and r['方案']==nm+'_'+b
        T=int(float(r['时长_s']))
        base=(out/r['数据文件']).parent
        raw=lambda k:np.loadtxt(base/(k+'.csv'),delimiter=',',skiprows=1,ndmin=2)
        y,tr,surf=raw('response'),raw('tracking'),raw('elevator')
        assert all(np.isfinite(x).all() for x in (y,tr,surf))
        t=y[:,0];N=T*500
        assert len(y)==len(surf)==N==10*len(tr)==int(r['总拍数'])
        np.testing.assert_allclose(t,np.arange(N)/500,rtol=0,atol=1e-8)
        np.testing.assert_allclose(t,surf[:,0],atol=1e-9)
        np.testing.assert_allclose(t[::10],tr[:,0],atol=1e-9)
        a,p,q,v,ail,ele=y[:,1:4],y[:,4:7],y[:,7:10],y[:,10],y[:,12],y[:,13]
        rr=np.sqrt(np.mean((tr[:,1]-tr[:,2])**2))
        e=a[::10]-tr[:,3,None]
        pr=np.sqrt(np.mean(e[50:]**2))
        assert abs(rr-float(r['滚转RMSE_deg']))<1e-8 and abs(pr-float(r['俯仰RMSE_deg']))<1e-8
        assert (ail<=0).sum()==int(r['副翼触限拍']) and (ele<=0).sum()==int(r['升降舵触限拍'])
        ident=dict(id=r['编号'],scenario=sc,variant=nm,B=r['俯仰PID目标权重'])
        row=dict(**ident,roll_rmse=rr,pitch_rmse=pr,roll_absmax=np.abs(tr[:,2]).max(),pitch_err_absmax=np.abs(e[50:]).max(),Vmax=v.max(),N=N,delta_e_absmax=np.abs(surf[:,1:4]).max())
        for tag,m in [('ail',ail),('ele',ele)]:
            sat=np.where(m<=0)[0]
            row.update({tag+'_ticks':len(sat),tag+'_min_us':m.min(),tag+'_first_s':t[sat[0]] if len(sat) else '',
                        tag+'_first_V':v[sat[0]] if len(sat) else '',tag+'_last_s':t[sat[-1]] if len(sat) else ''})
        row.update(p_end_std=p[-1000:].std(0).max(),q_end_std=q[-1000:].std(0).max())
        metrics.append(row)
        sig=[tr[:,0]];head=['t_s']
        for j,k in enumerate('ABC'):
            params=read((out/r['参数目录']/k/'params.cfg').read_bytes(),k)
            Kp,Ki,Kd,FF=[float(params[u+'_pitch_rate:float']) for u in ('Kp','Ki','Kd','Kff')]
            assert Kd==0 and all(float(params[u])==float(z) for u,z in (('B_loop_pitch:float',ident['B']),('B_loop_roll:float',r['滚转PID目标权重_A'])))
            ts,thetaCmd,rate,feedback,u,mode=raw('loop_'+k).T
            np.testing.assert_allclose(ts/1e6,tr[:,0],atol=1e-8)
            if j==0:
                np.testing.assert_allclose(np.rad2deg(thetaCmd),tr[:,3],atol=.00005)
            else:
                # The side boards receive pitch targets in whole milliradians.
                np.testing.assert_allclose(1000*thetaCmd,np.round(1000*thetaCmd),atol=1e-7)
            if b=='b1':
                ref_profile=base.with_name(nm+'_b01')
                np.testing.assert_array_equal(thetaCmd,np.loadtxt(ref_profile/f'loop_{k}.csv',delimiter=',',skiprows=1,usecols=1))
            assert np.all(mode==0)
            P=Kp*(rate-feedback); F=FF*rate; I=u-P-F
            maxI=Ki*float(params['i_limit_pitch_rate:float'])
            assert abs(I[0])<2e-6 and np.max(np.abs(I))<maxI+2e-6
            sig +=[P,I,F,u];head+=[f'{k}_{z}' for z in ('P','I_est','FF','out')]
            ratios.append(dict(**ident,board=k,Ti=Kp/Ki,max_I_allowed=maxI,P_absmax=abs(P).max(),I_absmax=abs(I).max(),
                               I_percent=100*abs(I).max()/maxI,P_std_28to30=P[1400:1500].std() if sc in ('speed','speed20') else '',
                               I_std_28to30=I[1400:1500].std() if sc in ('speed','speed20') else ''))
        np.savetxt(base/'terms.csv',np.array(sig).T,delimiter=',',header=','.join(head),comments='',fmt='%.12g')
        if sc not in ('speed','speed20'):continue
        stats={}
        for tag,mat in [('p',p),('q',q)]:
            s=mat[6000:19000].reshape(26,500,3).std(axis=1)
            i,j=np.unravel_index(s.argmax(),s.shape)
            stats[tag+'_worst_std']=s.max();stats[tag+'_start']=12+i;stats[tag+'_board']='ABC'[j]
        for start in range(0,41):
            sl=slice(start*500,(start+2)*500)
            pB,pC,qA,qB,qC=[spectrum(x[sl]) for x in (p[:,1],p[:,2],q[:,0],q[:,1],q[:,2])]
            fP=40+np.argmax(abs(pB[40:801])**2+abs(pC[40:801])**2)
            fQ=40+np.argmax(abs(qA[40:801])**2+abs(qB[40:801])**2+abs(qC[40:801])**2)
            def phase(x,y,k):
                return abs(float(np.angle(x[k]*y[k].conj(),deg=True)))
            w=dict(**ident,start=start,end=start+2,air=v[sl].mean(),theta_pp_max=np.ptp(a[sl],axis=0).max(),
                   p_std=p[sl].std(0).max(),q_std=q[sl].std(0).max(),p_Hz=fP/20,q_Hz=fQ/20,
                   pB_amp=abs(pB[fP]),qA_amp=abs(qA[fQ]),qB_amp=abs(qB[fQ]),pBC_deg=phase(pB,pC,fP),
                   qBC_deg=phase(qB,qC,fQ),qAB_deg=phase(qA,qB,fQ),
                   satA=(ail[sl]<=0).sum(),satE=(ele[sl]<=0).sum())
            windows.append(w)
            if start==28:peak.append(dict(**w,**stats))
    for name,values in (('metrics',metrics),('speed',peak),('windows',windows),('integral',ratios)):
        if values:writecsv(out/'tables'/(name+'.csv'),values)
    print(len(rows),'matched conditions and traces,',len(windows),'windows,',len(ratios),'PID histories')

if __name__=='__main__':measure(Path(sys.argv[1]) if len(sys.argv)>1 else Path('.'))

"""Free response to a differential elevator pulse, relative to an identical no-pulse simulation."""
from measure import *
from graphs import Page
from plot import S
def pulse(root):
    fig=Page('不接飞控的脉冲响应　/　主翼扭转刚度','左列是各机的 q 变化量，右列是中机相对两侧平均的变化量。每条曲线都已减去同刚度下无脉冲的响应。',['中机 A','侧机 B','侧机 C'],3,'油门 0.17，0.20–0.22 s 给定升降舵 +1°、−0.5°、−0.5°。500 Hz 全部采样点，角速度单位为 °/s。')
    fig.pen.rectangle((1110*S,110*S,1380*S,151*S),fill='#edf4f7')
    out=[]
    for n,g in enumerate([35,70,140]):
        a=np.loadtxt(root/'pulse'/('pulse%d.csv'%g),skiprows=1,delimiter=',')
        assert a.shape==(601,16)
        np.testing.assert_allclose(a[:,1:4]-a[:,4:7],a[:,7:10],atol=1e-10)
        x=a[:,7]-.5*(a[:,8]+a[:,9])
        assert np.max(abs(x[:100]))<1e-11
        h=np.where((x[1:-1]>x[:-2])&(x[1:-1]>=x[2:]))[0]+1
        h=h[h>120]
        freq=3/(a[h[3],0]-a[h[0],0])
        out.append(dict(GJ=g,minV=a[:,10:].min(),maxV=a[:,10:].max(),peak1_s=a[h[0],0],peak4_s=a[h[3],0],frequency_Hz=freq,peak1=x[h[0]],peak4=x[h[3]],peak4_over_peak1=x[h[3]]/x[h[0]]))
        fig.sub(0,n,a[:,0],list(a[:,7:10].T),f'GJ = {g} N·m²　/　各机 Δq',scale=(-1.25,1.25,[-1,-.5,0,.5,1]))
        fig.sub(1,n,a[:,0],[x],f'ΔqA − (ΔqB + ΔqC)/2　/　约 {freq:.1f} Hz',scale=(-1.8,1.8,[-1.5,-.75,0,.75,1.5]))
    write(root/'tables/pulse.csv',out)
    fig.save(root/'overview/pulse.png')
if __name__=='__main__':pulse(Path(sys.argv[1]))

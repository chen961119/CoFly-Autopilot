"""Match InitTony3 projection. Engine nodes in board order, structural frame right/forward/up."""
import csv
import numpy as np
from plant import plant, case
from flight_logs import ROOT, OUT


def slopes(path, speed):
    data=np.fromfile(path,dtype='<f8')
    assert len(data)==5689 and list(data[:3])==[3,31,30]
    xyz=data[10:103].reshape(31,3)
    R=data[103:382].reshape(31,3,3).transpose(0,2,1)
    M=np.zeros((31,6,6))
    M[:,:3,:3]=data[382:413,None,None]*np.eye(3)
    for e in data[413:4583].reshape(30,139):
        for j in range(2):
            T=e[13+9*j:22+9*j].reshape(3,3).T
            D=np.kron(np.eye(2),T)
            M[int(e[j])-1]+=.5*e[2]*(D@e[31:67].reshape(6,6).T@D.T)
    for j in range(3):
        i=2+4*j
        M[i,:3,:3]-=data[-2]*np.eye(3)
        M[i,3,3]+=data[-1];M[i,5,5]+=data[-1]
        tail=M[13+6*j:19+6*j]
        tail*=1+data[-2]/tail[:,0,0].sum()
    info,_,B,_=plant(speed=speed,case_file=str(path).encode())
    for board,k in enumerate((1,0,2)):
        i=2+4*k
        nodes=list(range(i-2,i+3))+list(range(13+6*k,19+6*k))
        weights=np.array([.5 if j in (4,8) else 1 for j in nodes])
        mass=weights@M[nodes,0,0]
        cg=(weights*M[nodes,0,0])@xyz[nodes]/mass
        np.testing.assert_allclose([mass,-cg[1]],info[4:6],atol=1e-10)
        def moment(center):
            v=np.zeros((31,6))
            v[:,:3]=np.einsum('nji,nj->ni',R,np.cross([1.,0.,0.],xyz-center))
            v[:,3:]=R[:,0,:]
            inertia=weights@np.einsum('ni,nij,nj->n',v,M,v)[nodes]
            # Static geometric projection of the full load derivative, no servo or PID factors.
            m=(np.einsum('nij,nj->ni',M,v).reshape(-1)@B[:186,3*board:3*board+3])
            return inertia, m[1],m[1]/inertia,(m[0]+m[2])/inertia
        I,Mde,G,Gqa=moment(xyz[i])
        Ic,_,Gc,_=moment(cg)
        np.testing.assert_allclose(Ic,info[7],atol=1e-10)
        lift=-np.linalg.norm(B[6*i+1:6*i+3,[board*3,board*3+2]].sum(1))
        yield dict(board='ABC'[board],V=speed,span_I=I,cg_I=Ic,dMde=Mde,Gqe_spar=G,Gqe_cg=Gc,
                   Gqa_spar=Gqa,Gnz=lift,Gnz_per_V2=lift/speed**2,Gqe_per_V2=G/speed**2)


if __name__=='__main__':
    rows=[]
    for model,filename in [('reference',case.decode()),('installed',ROOT/'plants/flexible/data/case3.bin')]:
        for speed in [10,12.2,13,15,17]:
            for row in slopes(filename,speed):
                rows.append(dict(model=model,**row))
                if speed in (10,13,15,17) and row['board']!='C':
                    print(model,row['board'],speed,*[round(row[x],5) for x in ('Gqe_spar','Gqe_cg','Gnz','Gqa_spar')])
    with (OUT/'effectiveness.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

"""ctypes bridge to the offline probe. Inputs in physical units, board order ABC."""
import ctypes as ct
import numpy as np
from flight_logs import ROOT, OUT

DEFAULT = np.array([0.,0.,1.,1.,1.,1.])
case = str(OUT / "fit_input.bin").encode()
lib = ct.CDLL(str(OUT/"probe.dll"))
ptr = ct.c_void_p
lib.probe.argtypes = [ct.c_char_p,ptr,ptr,ptr,ptr,ct.c_int,ptr,ptr]
lib.probe.restype = ct.c_int

def plant(par=DEFAULT,linear=True,command=None,speed=10.,case_file=case):
    par = np.ascontiguousarray(par,dtype=float)
    assert par.shape==(6,) and np.all(np.isfinite(par))
    assert 6 <= speed <= 24
    par = np.append(par, speed)
    info = np.zeros(10)
    a = np.zeros((552,552), order='F') if linear else None
    b = np.zeros((552,12), order='F') if linear else None
    x = np.ascontiguousarray(command,dtype=float) if command is not None else np.empty((0,12))
    assert x.ndim==2 and x.shape[1]==12 and np.isfinite(x).all()
    y = np.zeros((len(x),21))
    status = lib.probe(case_file,par.ctypes.data,info.ctypes.data,a.ctypes.data if linear else None,
                       b.ctypes.data if linear else None,len(x),x.ctypes.data,y.ctypes.data)
    if status or not np.isfinite(y).all(): raise ValueError("Failed trial "+str(par))
    return info,a,b,y

lib.shortRuns.argtypes=[ct.c_char_p,ptr,ct.c_int,ct.c_int,ptr,ptr,ptr]
lib.shortRuns.restype=ct.c_int

def short_runs(par,speed,initial,inputs):
    x=np.ascontiguousarray(initial,dtype=float)
    u=np.ascontiguousarray(inputs,dtype=float)
    p=np.ascontiguousarray(np.append(par,speed),dtype=float)
    assert p.shape==(7,) and x.shape==(len(u),2) and u.ndim==3 and u.shape[2]==2
    assert np.isfinite(u).all() and np.isfinite(x).all()
    y=np.empty(u.shape[:2],dtype=float)
    if lib.shortRuns(case,p.ctypes.data,len(u),u.shape[1],x.ctypes.data,u.ctypes.data,y.ctypes.data):
        raise ValueError("Nonlinear integration failed")
    assert np.all(np.isfinite(y))
    return y

# Angular body rates in p, q, r order. Structural axes are right, forward, up.
RATE_IDX = np.array([6*i+j for i in (6,2,10) for j in (4,3,5)])
SIGNS = np.tile([1.,1.,-1.],3)

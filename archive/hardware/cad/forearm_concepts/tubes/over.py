"""Overhang area (steeper than 45 deg, not on the bed) for a print direction."""
import sys
import numpy as np, cad as C
from vtkmodules.util.numpy_support import vtk_to_numpy
for n,up in (("lane_P",(1,0,0)),("lane_N",(-1,0,0)),("tray_P",(-1,0,0)),("tray_N",(1,0,0)),("guide",(0,0,1))):
    V,T=C.load(n).tessellate(.05,.2); V=np.array([v.toTuple() for v in V]); T=np.array(T); a=np.cross(V[T[:,1]]-V[T[:,0]],V[T[:,2]]-V[T[:,0]]); a=a*np.sign((V[T[:,0]]*a).sum()); A=np.linalg.norm(a,axis=1)/2; nz=(a@np.array(up))/(2*A+1e-12); h=V@np.array(up); hc=h[T].mean(1); h0=hc.min(); bed=hc<h0+.03; o=(nz<-.72)&~bed
    print(n,"bed contact mm2",round(A[bed].sum()),"overhang mm2",round(A[o].sum()),"heights",[(b,round(A[o&(np.floor(hc-h0)==b)].sum(),1)) for b in range(0,10)])

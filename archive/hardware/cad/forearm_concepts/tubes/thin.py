"""Thin walls in the plane of the printed layers: plate printed on its back or front, so slices across x. Counts places thinner than .38 mm."""
import sys
import numpy as np, cad as C
from scipy import ndimage as nd
n=sys.argv[1]; s=C.load(n); ax=sys.argv[2]; h=.05
if n.endswith("_N"): s=C.rz(s,180)
import vtk
from vtkmodules.util.numpy_support import vtk_to_numpy
pd=s.toVtkPolyData(.05,.3,False); b=pd.GetBounds(); k="xyz".index(ax); u,v=[i for i in range(3) if i!=k]
for c in np.arange(b[2*k]+.15,b[2*k+1],.8):
    pl=vtk.vtkPlane(); o=[0,0,0]; o[k]=c; nn=[0,0,0]; nn[k]=1; pl.SetOrigin(o); pl.SetNormal(nn)
    cu=vtk.vtkCutter(); cu.SetCutFunction(pl); cu.SetInputData(pd); st=vtk.vtkStripper(); st.JoinContiguousSegmentsOn(); cl=vtk.vtkCleanPolyData(); cl.SetInputConnection(cu.GetOutputPort()); st.SetInputConnection(cl.GetOutputPort()); st.Update(); q=st.GetOutput()
    from matplotlib.path import Path
    if not q.GetNumberOfLines(): continue
    P=vtk_to_numpy(q.GetPoints().GetData()); L=vtk_to_numpy(q.GetLines().GetData()); i=0; g=np.zeros((int((b[2*u+1]-b[2*u])/h)+4,int((b[2*v+1]-b[2*v])/h)+4),bool); U,V=np.meshgrid(b[2*u]+h*(np.arange(g.shape[0])-1.5),b[2*v]+h*(np.arange(g.shape[1])-1.5),indexing="ij"); XY=np.c_[U.ravel(),V.ravel()]
    while i<len(L):
        m=L[i]; w=P[L[i+1:i+1+m]][:,[u,v]]; i+=m+1
        if m>3: lo,hi=w.min(0),w.max(0); sl=(slice(max(0,int((lo[0]-b[2*u])/h)),int((hi[0]-b[2*u])/h)+4),slice(max(0,int((lo[1]-b[2*v])/h)),int((hi[1]-b[2*v])/h)+4)); a=np.c_[U[sl].ravel(),V[sl].ravel()]; g[sl]^=Path(w).contains_points(a).reshape(U[sl].shape)
    r=int(round(.19/h)); y,x=np.ogrid[-r:r+1,-r:r+1]; thin=g&~nd.binary_dilation(nd.binary_erosion(g,x*x+y*y<=r*r+1),x*x+y*y<=(r+1)**2+1); lab,m=nd.label(thin); out=[]
    for j,sl in enumerate(nd.find_objects(lab),1):
        A=(lab[sl]==j).sum()*h*h
        if A>.12: out.append((round(A,1),tuple(round(float(b[2*d]+h*(sl[e].start+sl[e].stop)/2),1) for e,d in enumerate((u,v)))))
    print(ax,round(c,2),"thin places",len(out),sorted(out,reverse=True)[:6])

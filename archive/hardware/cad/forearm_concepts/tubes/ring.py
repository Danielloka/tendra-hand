"""How much plastic surrounds every tube end: share of the ring (0.3 outside the hole) that is solid, along the hole. Inner holes count tray + wall."""
import sys; pass
import cad as C, numpy as np
from cad import rz
from OCP.BRepClass3d import BRepClass3d_SolidClassifier as K
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN
low=9
for F in sys.argv[1]:
    a=0 if F=="P" else 180; lane=rz(C.load("lane_"+F),-a); tray=rz(C.load("tray_"+F),-a); k={"A":K(tray.wrapped),"B":K(lane.wrapped)}
    for t in C.T(F):
        s,d=np.array(t["stop"]),C.seat_dir(t); u=np.array([1.,0,0]); v=np.cross(d,u); row=[]
        for q in (-.75,1,2.5,4,5.5,7):
            r=(C.HOLE/2 if q<0 else np.interp(q,[0,5,7.5],[C.SEAT[0]/2,C.SEAT[1]/2,C.MOUTH[0]/2]))+.3; n=0
            for w in np.arange(24)*np.pi/12:
                p=s+d*q+r*(u*np.cos(w)+v*np.sin(w)); c=k[t["layer"]]; c.Perform(gp_Pnt(*map(float,p)),1e-4); n+=c.State()==TopAbs_IN
            row.append(round(n/24*100))
        print(F,t["layer"],t["slot"],f'{t["name"]:22s}',"solid % at -0.75 1 2.5 4 5.5 7:",row,"stop y,z",[round(float(x),1) for x in s[1:]])

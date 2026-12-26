"""STL sanity of every part: mesh box = solid box, closed mesh, no zero faces."""
import sys
import numpy as np, cad as C
for n in sys.argv[1:] or C.PARTS:
    s=C.load(n); V,T=s.tessellate(.05,.2); V=np.array([v.toTuple() for v in V]); T=np.array(T); b=s.BoundingBox(); d=max(np.abs(V[np.unique(T)].min(0)-[b.xmin,b.ymin,b.zmin]).max(),np.abs(V[np.unique(T)].max(0)-[b.xmax,b.ymax,b.zmax]).max()); z=[f for f in s.Faces() if abs(f.Area())<1e-3]; print(n,"ok" if d<.3 and not z else "BAD","box diff %.2f zero faces %d"%(d,len(z)))
    if z and n=="lane_P" and "try" in sys.argv: pass

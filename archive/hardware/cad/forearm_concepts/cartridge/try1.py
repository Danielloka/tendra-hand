import time
from strings import *
for tag,kw in {"28 tilt 12-6":{}, "32.3 tilt 10-5":dict(pitch=32.3,tilt=(10,8,6,5)),"28 low":dict(z0=-150.),"28 taper":dict(tilt=(12,11,10,9),dy=(0,1,2,3))}.items():
    t=time.time(); sv=inline(**kw); n=Net(sv); t1=time.time(); r=solve(sv,net=n,iters=600); report(r,tag); print("   s",round(t1-t),round(time.time()-t))
    if r:
        for a in sorted(r['strands'],key=lambda a:-a['turn'])[:5]: print("    ",a['servo'],a['kind'],a['name'],a['turns'].round(1),round(a['fleet'],1),a['path'].round(1).tolist())
        fl=np.array([a['fleet'] for a in r['strands']]).reshape(-1,2); print("   fleet by servo", fl.round(1).tolist()[:8])

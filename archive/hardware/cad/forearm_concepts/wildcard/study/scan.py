"""Compare bay topologies with the strand router. python scan.py [iterations]"""
import sys, time
import params as P, layout as L
t0 = time.time(); N = int(sys.argv[1]) if len(sys.argv) > 1 else 40
def three(p=18.3, z=-132., n=5, nc=6): return [("RA",1,p,z,n),("RB",1,-p,z,n),("LC",-1,0.,z,nc)]
JR10 = L.JR + ["middle_pip", "ring_mcp_flex"]; JL6 = [j for j in L.JOINTS if j not in JR10]
def elbow(p, z=-132.):
    ze = z - 4 * 28.0
    return [("RA",1,p,z,4),("RB",1,-p,z,4),("LC",-1,0.,z,4),("RE",1,8.6,ze,1),("RF",1,-25.8,ze,1),("LE",-1,-8.6,ze,1),("LF",-1,25.8,ze,1)]
JR11 = JR10
CASES = {
 "3 cols E1": dict(E=1., COLS=three(18.6), HALF_Y=33.), "3 cols E3": dict(E=3., COLS=three(18.6), HALF_Y=33.),
 "elbow p19 E1": dict(E=1., COLS=elbow(19.), HALF_Y=34.), "elbow p20 E1": dict(E=1., COLS=elbow(20.), HALF_Y=36.), "elbow p20 E3": dict(E=3., COLS=elbow(20.), HALF_Y=36.),
}
for nm, k in CASES.items():
    P.HALF_Y = 41.8
    for a, v in k.items(): setattr(P, a, v)
    L.SPLIT = {"R": JR10, "L": JL6} if nm.startswith(("3", "elb")) else {"R": L.JR, "L": L.JL}
    bot = min(s["z"] - P.TAB_DN for s in P.servos())
    for side in "RL":
        try:
            c, r, m = L.search(side, N, 0, False); print(nm, side, "bot", round(bot), L.report(r, c), round(time.time() - t0), flush=True)
            if "-v" in sys.argv: L.show(c, r)
        except Exception as e: print(nm, side, repr(e)[:90])

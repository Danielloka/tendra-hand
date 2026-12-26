import params as P, layout as L,time,sys
t=time.time(); P.E=3.4; n=int(sys.argv[1])
for a,b,ra,rb,eye in [(9.2,27.2,14,14,3.4),(9.2,27.2,24,10,3.4),(9.2,27.2,14,14,2.6)]:
  P.EYE_PITCH=eye; P.COLS=P.cols44(a,b,P.Z_CROWN-ra,P.Z_CROWN-rb);P.HALF_Y=41.;L.SPLIT={'R':L.JR,'L':L.JL}
  for s in 'RL':
    c,r,m=L.search(s,n,0,False);print((a,b,ra,rb,eye),s,"bot",round(min(q["z"]-P.TAB_DN for q in P.servos())),L.report(r,c),round(time.time()-t),flush=True);L.show(c,r)

import trimesh,sys
for n in sys.argv[1:]:
    m=trimesh.load(f"out/parts/{n}.stl"); print(n,"watertight",m.is_watertight,"cm3",round(m.volume/1000,2),"pieces",len(m.split(only_watertight=False)))

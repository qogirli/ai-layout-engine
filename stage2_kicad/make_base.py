"""Prepare the KiCad board without modifying the source Altium file."""
import json, math
from collections import defaultdict
import pcbnew as p
b=p.LoadBoard('stage2_kicad/imported.kicad_pcb')
# Identify closed connected Edge.Cuts contours before any other changes.
es=[d for d in b.GetDrawings() if d.GetLayer()==p.Edge_Cuts]
by=defaultdict(list)
for i,e in enumerate(es):
 for v in (e.GetStart(),e.GetEnd()): by[(v.x,v.y)].append(i)
groups=[]; seen=set()
for i in range(len(es)):
 if i in seen: continue
 todo=[i]; seen.add(i); group=[]; pts=[]
 while todo:
  e=es[todo.pop()]; group.append(e)
  for v in (e.GetStart(),e.GetEnd()):
   pts.append((v.x/1e6,v.y/1e6))
   for j in by[(v.x,v.y)]:
    if j not in seen: seen.add(j); todo.append(j)
 xs=[a for a,_ in pts]; ys=[c for _,c in pts]
 groups.append((group,(min(xs),min(ys),max(xs),max(ys))))
main=max(groups,key=lambda g:(g[1][2]-g[1][0])*(g[1][3]-g[1][1]))
# Reconstruct polygon vertices for point-in-polygon test, ignoring segment direction.
remaining=main[0][:]; e=remaining.pop(0); a=e.GetStart(); end=e.GetEnd(); poly=[(a.x/1e6,a.y/1e6),(end.x/1e6,end.y/1e6)]
while remaining:
 for i,e in enumerate(remaining):
  s,t=e.GetStart(),e.GetEnd()
  if (s.x,s.y)==(end.x,end.y): end=t
  elif (t.x,t.y)==(end.x,end.y): end=s
  else: continue
  poly.append((end.x/1e6,end.y/1e6)); remaining.pop(i); break
 else: raise RuntimeError('main outline not connected')
def inside(x,y):
 c=False
 for (x1,y1),(x2,y2) in zip(poly,poly[1:]):
  if (y1>y)!=(y2>y) and x<(x2-x1)*(y-y1)/(y2-y1)+x1: c=not c
 return c
holes=json.load(open('stage2_kicad/coord_transform.json',encoding='utf-8'))['holes']
for group,box in groups:
 if group is main[0]: continue
 x=(box[0]+box[2])/2; y=(box[1]+box[3])/2
 is_hole=any(math.hypot(x-h['kicad_mm'][0],y-h['kicad_mm'][1])<0.1 for h in holes)
 keep=is_hole or inside(x,y)
 print('contour center',round(x,5),round(y,5),'keep',keep,'mounting_hole',is_hole)
 if not keep:
  for e in group: b.RemoveNative(e)
for x in list(b.GetTracks()): b.RemoveNative(x)
while list(b.Zones()): b.RemoveNative(list(b.Zones())[0])
for f in list(b.GetFootprints()):
 if not f.GetReference() and len(list(f.Pads()))==1 and not list(f.Pads())[0].GetNetname():
  print('removed unnamed pad footprint',f.GetPosition()); b.RemoveNative(f); continue
 f.SetLocked(False)
 if f.GetLayer()==p.B_Cu: f.Flip(f.GetPosition(),False)
for i,h in enumerate(holes,1):
 f=p.FOOTPRINT(b); f.SetReference('H%d'%i); f.SetValue('mounting hole clearance'); f.SetLayer(p.F_Cu)
 f.SetAttributes(p.FP_EXCLUDE_FROM_BOM | p.FP_EXCLUDE_FROM_POS_FILES)
 circle=p.PCB_SHAPE(f); circle.SetShape(p.SHAPE_T_CIRCLE); circle.SetLayer(p.F_CrtYd); circle.SetCenter(p.VECTOR2I(0,0)); circle.SetEnd(p.VECTOR2I(p.FromMM(5.5),0)); circle.SetWidth(p.FromMM(0.05)); f.Add(circle)
 f.SetPosition(p.VECTOR2I(p.FromMM(h['kicad_mm'][0]),p.FromMM(h['kicad_mm'][1]))); f.SetLocked(True); b.Add(f)
p.SaveBoard('stage2_kicad/base.kicad_pcb',b)
b=p.LoadBoard('stage2_kicad/base.kicad_pcb'); bb=b.GetBoardEdgesBoundingBox()
print('edge bbox mm',bb.GetX()/1e6,bb.GetY()/1e6,bb.GetWidth()/1e6,bb.GetHeight()/1e6)
print('footprints',len(list(b.GetFootprints())),'back',sum(f.GetLayer()==p.B_Cu for f in b.GetFootprints()),'tracks',len(list(b.GetTracks())),'copper_zones',sum(not z.GetIsRuleArea() for z in b.Zones()),'rule_areas',sum(z.GetIsRuleArea() for z in b.Zones()),'locked',[f.GetReference() for f in b.GetFootprints() if f.IsLocked()])
for f in b.GetFootprints():
 if f.GetReference() in ['H1','H2','H3','H4']:
  print(f.GetReference(),'position',f.GetPosition(),'graphics',[(d.GetRadius()/1e6,d.GetCenter()) for d in f.GraphicalItems() if d.GetLayer()==p.F_CrtYd])



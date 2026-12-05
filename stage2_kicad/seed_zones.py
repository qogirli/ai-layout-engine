"""Deterministic zone shelf seeder; overlaps are left for the optimizer."""
import json, collections
import pcbnew as p
b=p.LoadBoard('stage2_kicad/base.kicad_pcb')
zones=json.load(open('stage2_kicad/zones.json',encoding='utf-8-sig')); trans=json.load(open('stage2_kicad/coord_transform.json',encoding='utf-8')); v=json.load(open('stage2_kicad/voltage_map_full.json',encoding='utf-8-sig'))
s=trans['forward']['scale']; ox=trans['forward']['x_offset_mm']; oy=trans['forward']['y_offset_mm']
parts={f.GetReference():f for f in b.GetFootprints() if f.GetReference() not in {'H1','H2','H3','H4'}}
assignment={r:z for z,data in zones.items() for r in data['refs']}
ignore={'PGND','SGND','+5V','+15V','+24V',''}
netsets={r:{q.GetNetname() for q in f.Pads()}-ignore for r,f in parts.items()}
for r in sorted(set(parts)-set(assignment)):
 scores=collections.Counter()
 for other,z in assignment.items():
  if other in netsets: scores[z]+=len(netsets[r] & netsets[other])
 winner=max(zones,key=lambda z:scores[z]); assignment[r]=winner; print('assignment',r,winner,'shared',scores[winner])
with open('stage2_kicad/zone_assignments.json','w',encoding='utf-8') as out: json.dump(assignment,out,indent=2,sort_keys=True); out.write('\n')
def bbox(fp):
 graphics=[g for g in fp.GraphicalItems() if g.GetLayer()==p.F_CrtYd]
 if not graphics: return fp.GetBoundingBox(False,False)
 box=graphics[0].GetBoundingBox()
 for g in graphics[1:]: box.Merge(g.GetBoundingBox())
 return box
for z,data in zones.items():
 if z=='Barrier_Straddle': continue
 x1,y1,x2,y2=data['rect_mil']; lo=ox+s*x1; hi=ox+s*x2; top=oy-s*y2; bottom=oy-s*y1
 fs=[parts[r] for r in assignment if assignment[r]==z and r in parts]
 for f in fs: f.SetOrientationDegrees(0)
 fs.sort(key=lambda f: -(bbox(f).GetWidth()*bbox(f).GetHeight()))
 x=lo; y=top; row=0
 for f in fs:
  box=bbox(f); w=box.GetWidth()/1e6; h=box.GetHeight()/1e6
  if w>hi-lo and h<=hi-lo:
   f.SetOrientationDegrees(90); box=bbox(f); w=box.GetWidth()/1e6; h=box.GetHeight()/1e6
  if x+w>hi and x>lo: x=lo; y+=row+0.5; row=0
  if y+h>bottom: y=top; row=0; print("zone overflow, reuse shelves",z,f.GetReference())
  cur=f.GetPosition(); f.SetPosition(p.VECTOR2I(round(cur.x+(x-box.GetX()/1e6)*1e6),round(cur.y+(y-box.GetY()/1e6)*1e6)))
  x+=w+0.5; row=max(row,h)
 print('zone',z,'count',len(fs),'shelf_bottom',round(y+row,3),'rect_bottom',round(bottom,3))
barriers=['T3','U3','U9','U14','CY3','CY4']
for i,ref in enumerate(barriers):
 f=parts[ref]; pads=[q for q in f.Pads() if q.GetLayerSet().Contains(p.F_Cu) or q.GetLayerSet().Contains(p.B_Cu)]
 def classification(q):
  n=q.GetNumber()
  if ref=='T3': return 'primary' if int(n)<=7 else 'secondary'
  if ref=='U3': return 'primary' if int(n)<=8 else 'secondary'
  if ref in ('U9','U14'): return 'secondary' if n in ('1','2') else 'primary'
  if ref=='CY4': return 'secondary' if q.GetNetname()=='$2N4243' else 'primary'
  return 'secondary' if v.get(q.GetNetname())==640 else 'primary'
 if ref=='CY4': print('CY4 warning no 640 V net; using shared CY3 midpoint $2N4243 as secondary-facing pad')
 found=False
 for angle in (0,90,180,270):
  f.SetOrientationDegrees(angle)
  primary=[q.GetPosition().x for q in pads if classification(q)=='primary']; secondary=[q.GetPosition().x for q in pads if classification(q)=='secondary']
  if primary and secondary and min(secondary)>max(primary): found=True; break
 if not found: raise RuntimeError('Cannot orient '+ref)
 f.SetPosition(p.VECTOR2I(p.FromMM(ox+s*10250),p.FromMM(oy-s*(3900+i*(1900/5)))))
 print('barrier',ref,'angle',angle,'center',f.GetPosition())
p.SaveBoard('stage2_kicad/seed_zones.kicad_pcb',b)
for f in b.GetFootprints():
 if f.GetReference() in barriers or f.GetReference().startswith(('J','CN')): f.SetLocked(True)
p.SaveBoard('stage2_kicad/work/seed_zones_anchor.kicad_pcb',b)



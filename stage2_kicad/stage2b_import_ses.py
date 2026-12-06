"""Import a Freerouting session into a fresh copy of the placement board.
The locked via arrays of apply_trunks.py are written to the DSN as wiring and come back from the session as a second copy
(KiCad DRC: holes_co_located, 27 in the cp14 test): after the import, vias at the same place on the same net are merged, the locked one stays.
Vias whose drill left less than the minimum annular ring (KiCad takes the drill from the net class) get the drill of their padstack back,
tracks below the minimum width get the minimum (fix_via_drill.py)."""
import sys,pcbnew as p
src,ses,dst=sys.argv[1:];b=p.LoadBoard(src)
if not p.ImportSpecctraSES(b,ses):raise RuntimeError('ImportSpecctraSES failed')
# the guard wires of the trunk pours (pour_guard.py, GUARD_WIDTH_MM = 0.086) exist only for the router: they come back from the session and are removed here by their width
guard=[t for t in b.GetTracks() if t.Type()!=p.PCB_VIA_T and abs(t.GetWidth()-86000)<=600]
for t in guard:b.Remove(t)
seen={};removed=0
vias=[t for t in b.GetTracks() if t.Type()==p.PCB_VIA_T]
for via in sorted(vias,key=lambda v:not v.IsLocked()):   # locked first: it is the one that stays
    pos=via.GetPosition();key=(round(pos.x/1000),round(pos.y/1000),via.GetNetCode())   # 1 um grid
    if key in seen:b.Remove(via);removed+=1
    else:seen[key]=via
p.SaveBoard(dst,b)
import fix_via_drill   # a via keeps its padstack's drill (diameter / 2), not the drill of its net class
text,fixed=fix_via_drill.fix_text(open(dst,encoding='utf-8').read())
text,widened=fix_via_drill.fix_track_width(text)   # and no track below the board's minimum width (Freerouting narrows wires at tight pin exits)
if fixed or widened:open(dst,'w',encoding='utf-8',newline='').write(text)
print('session imported',dst,'guard wire pieces removed',len(guard),'duplicate vias removed',removed,'via drills fixed',fixed,'tracks widened',widened)

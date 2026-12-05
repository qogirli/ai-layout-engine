"""Remove temporary BODY apertures and restore any back-side part to front."""
import sys
import pcbnew as p
src,dst=sys.argv[1:]
b=p.LoadBoard(src); count=0; flips=[]
for f in b.GetFootprints():
 for pad in list(f.Pads()):
  layers=pad.GetLayerSet()
  temporary=(f.GetReference() not in {'H1','H2','H3','H4'} and pad.GetAttribute()==p.PAD_ATTRIB_SMD and layers.Contains(p.F_Fab if f.GetLayer()!=p.B_Cu else p.B_Fab) and not layers.Contains(p.F_Cu) and not layers.Contains(p.B_Cu))
  if pad.GetNumber()=='BODY' or temporary: f.RemoveNative(pad); count+=1
 if f.GetLayer()==p.B_Cu:
  flips.append(f.GetReference()); f.Flip(f.GetPosition(),False)
p.SaveBoard(dst,b)
print('BODY pads removed:',count,'footprints flipped to F.Cu:',len(flips),'refs:',','.join(flips))


"""Expand a KiCad fit-to-board SVG viewport to include off-board footprints."""
import sys,re,pcbnew as p
pcb,svg=sys.argv[1:];b=p.LoadBoard(pcb);edge=b.GetBoardEdgesBoundingBox(); ox=edge.GetX()/1e6+0.025;oy=edge.GetY()/1e6+0.025
boxes=[f.GetBoundingBox(True,True) for f in b.GetFootprints()]; left=min([0]+[q.GetX()/1e6-ox-2 for q in boxes]);top=min([0]+[q.GetY()/1e6-oy-2 for q in boxes]);right=max([edge.GetWidth()/1e6]+[(q.GetX()+q.GetWidth())/1e6-ox+2 for q in boxes]);bottom=max([edge.GetHeight()/1e6]+[(q.GetY()+q.GetHeight())/1e6-oy+2 for q in boxes])
s=open(svg,encoding='utf-8').read();s,n=re.subn(r'width="[\d.]+mm" height="[\d.]+mm" viewBox="[^"]+"',f'width="{right-left:.4f}mm" height="{bottom-top:.4f}mm" viewBox="{left:.4f} {top:.4f} {right-left:.4f} {bottom-top:.4f}"',s,count=1)
if n!=1:raise ValueError('SVG viewBox not found')
open(svg,'w',encoding='utf-8').write(s);print('viewport',left,top,right,bottom)

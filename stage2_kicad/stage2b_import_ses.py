"""Import a Freerouting session into a fresh copy of the placement board."""
import sys,pcbnew as p
src,ses,dst=sys.argv[1:];b=p.LoadBoard(src)
if not p.ImportSpecctraSES(b,ses):raise RuntimeError('ImportSpecctraSES failed')
p.SaveBoard(dst,b);print('session imported',dst)

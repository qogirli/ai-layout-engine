"""Remove obsolete imported copper zones and rule areas from a board."""
import sys,pcbnew as p
path=sys.argv[1];b=p.LoadBoard(path);z=list(b.Zones());print(path,'removed copper',sum(not q.GetIsRuleArea() for q in z),'rule areas',sum(q.GetIsRuleArea() for q in z))
while list(b.Zones()): b.RemoveNative(list(b.Zones())[0])
p.SaveBoard(path,b)

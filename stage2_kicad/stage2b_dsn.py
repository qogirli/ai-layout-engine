"""Export the Specctra DSN and verify the KiCad project and all signal layers."""
import sys,pcbnew as p
src,dst=sys.argv[1:];b=p.LoadBoard(src)
for layer in [p.F_Cu,p.In1_Cu,p.In2_Cu,p.B_Cu]:
 if b.GetLayerType(layer)!=p.LT_SIGNAL:raise ValueError('Copper layer is not signal: '+str(layer))
for net,expected in {'AC_L':'Mains','PE':'ProtectiveEarth','VBUS1':'DirectCurrentBus','PGND':'PGND','+24V':'PowerRail','+5V':'LogicRail','VISOUT':'LogicRail','I_SHUNT':'ShuntKelvin'}.items():
 n=b.FindNet(net)
 if not n or n.GetNetClassName()!=expected:raise ValueError('net class mismatch: '+net)
 print(net,n.GetNetClassName())
if not p.ExportSpecctraDSN(b,dst):raise RuntimeError('ExportSpecctraDSN failed')
print('DSN exported',dst)

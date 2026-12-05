"""Set all copper layers to signal for the four-layer routing trial."""
import sys,pcbnew as p
b=p.LoadBoard(sys.argv[1])
for layer in [p.F_Cu,p.In1_Cu,p.In2_Cu,p.B_Cu]:
 print('layer',layer,'old_type',b.GetLayerType(layer),'set_signal',b.SetLayerType(layer,p.LT_SIGNAL),'new_type',b.GetLayerType(layer))
p.SaveBoard(sys.argv[1],b)

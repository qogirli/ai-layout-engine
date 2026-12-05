"""Layer roles for the stage 2C routing trial (KiCad 10 python):
F.Cu, In2.Cu, B.Cu = signal; In1.Cu = power (PGND / SGND planes only).
With In1 as a signal layer Freerouting ran ~2 m of tracks through the ground planes.
usage: <KiCad python> stage2c_layers.py board.kicad_pcb"""
import sys
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
roles = {pcbnew.F_Cu: pcbnew.LT_SIGNAL, pcbnew.In1_Cu: pcbnew.LT_POWER,
         pcbnew.In2_Cu: pcbnew.LT_SIGNAL, pcbnew.B_Cu: pcbnew.LT_SIGNAL}
for layer, role in roles.items():
    board.SetLayerType(layer, role)
    print(board.GetLayerName(layer), 'power' if board.GetLayerType(layer) == pcbnew.LT_POWER else 'signal')
pcbnew.SaveBoard(sys.argv[1], board)

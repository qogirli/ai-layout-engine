"""Dump every pad's world position, layer side and net to CSV (KiCad 10 python).
usage: <KiCad python> dump_pads.py board.kicad_pcb out.csv"""
import sys, csv
import pcbnew

board = pcbnew.LoadBoard(sys.argv[1])
with open(sys.argv[2], 'w', newline='', encoding='utf-8') as handle:
    writer = csv.writer(handle)
    writer.writerow(['ref', 'pad', 'x_mm', 'y_mm', 'side', 'orientation_deg', 'net'])
    for footprint in board.Footprints():
        side = 'B' if footprint.IsFlipped() else 'F'
        for pad in footprint.Pads():
            position = pad.GetPosition()
            writer.writerow([footprint.GetReference(), pad.GetNumber(), round(pcbnew.ToMM(position.x), 4),
                             round(pcbnew.ToMM(position.y), 4), side, footprint.GetOrientationDegrees(), pad.GetNetname()])
print('done')

"""Fill every zone of a board and save it (KiCad python). The routed board from Freerouting has unfilled zones; the DC power-integrity
simulation reads the filled copper polygons from the board file.
usage: python fill_zones.py in.kicad_pcb out.kicad_pcb"""
import sys, pcbnew
board = pcbnew.LoadBoard(sys.argv[1])
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(sys.argv[2], board)
print('zones filled, saved', sys.argv[2])

"""Rebuild broken courtyards (KiCad 10 python).
Some imported footprints (originally at odd angles in Altium, e.g. EC10 138 deg, CY1 70.7 deg)
came in with a courtyard polygon that does not even contain their own pads.  For every footprint
whose courtyard does not contain all pads, delete the courtyard and draw a rectangle =
union(pads, silkscreen) + 0.25 mm, in footprint-local coordinates.
usage: <KiCad python> fix_bad_courtyards.py in.kicad_pcb out.kicad_pcb"""
import sys, pcbnew
source_path, destination_path = sys.argv[1:3]
board = pcbnew.LoadBoard(source_path)
MARGIN = pcbnew.FromMM(0.25)
fixed = []
for footprint in board.Footprints():
    if footprint.IsFlipped():
        continue
    position, orientation = footprint.GetPosition(), footprint.GetOrientationDegrees()
    footprint.SetOrientationDegrees(0)
    footprint.SetPosition(pcbnew.VECTOR2I(0, 0))  # board coordinates == footprint-local now
    courtyard_items = [item for item in footprint.GraphicalItems() if item.GetLayer() == pcbnew.F_CrtYd]
    pad_box = None
    for pad in footprint.Pads():
        box = pad.GetBoundingBox()
        if pad_box is None: pad_box = box
        else: pad_box.Merge(box)
    courtyard_box = None
    for item in courtyard_items:
        box = item.GetBoundingBox()
        if courtyard_box is None: courtyard_box = box
        else: courtyard_box.Merge(box)
    broken = pad_box is not None and courtyard_box is not None and not courtyard_box.Contains(pad_box)
    if broken:
        new_box = pcbnew.BOX2I(pad_box.GetPosition(), pad_box.GetSize())
        for item in footprint.GraphicalItems():
            if item.GetLayer() == pcbnew.F_SilkS:
                new_box.Merge(item.GetBoundingBox())
        new_box.Inflate(MARGIN)
        for item in courtyard_items:
            footprint.Remove(item)
        rectangle = pcbnew.PCB_SHAPE(footprint, pcbnew.SHAPE_T_RECT)
        rectangle.SetLayer(pcbnew.F_CrtYd)
        rectangle.SetWidth(pcbnew.FromMM(0.05))
        rectangle.SetStart(new_box.GetOrigin())
        rectangle.SetEnd(new_box.GetEnd())
        footprint.Add(rectangle)
        fixed.append((footprint.GetReference(), round(pcbnew.ToMM(new_box.GetWidth()), 2), round(pcbnew.ToMM(new_box.GetHeight()), 2)))
    footprint.SetOrientationDegrees(orientation)
    footprint.SetPosition(position)
pcbnew.SaveBoard(destination_path, board)
print('fixed courtyards:', fixed)

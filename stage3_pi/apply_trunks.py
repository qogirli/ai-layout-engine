"""Write the high-current trunks of stage3_pi/power_trunks.py into a KiCad board (KiCad python, run on lyl).

For every trunk net and copper layer: one zone per corridor polygon (outline + holes), solid pad connection (rule R15:
no thermal spokes on power pads), priority above the In1 / signal zones, minimum width 0.25 mm. The zone filler then
applies the real clearances (net-class matrix and custom rules of the board). Every 3 x 3 via array becomes 9 vias of
the net (rule C3: never a single via on a power net). The board is filled and saved; run kicad-cli DRC afterwards.
usage: python apply_trunks.py in.kicad_pcb trunks.json out.kicad_pcb"""
import sys, json, pcbnew

source_path, trunks_path, destination_path = sys.argv[1:4]
board = pcbnew.LoadBoard(source_path)
trunks = json.load(open(trunks_path, encoding='utf-8'))
LAYER = {'F.Cu': pcbnew.F_Cu, 'B.Cu': pcbnew.B_Cu}
TRUNK_PRIORITY = 10
def mm(v): return pcbnew.FromMM(float(v))

nets = board.GetNetsByName()
def net_of(name):
    found = nets.find(name)
    if found == nets.end(): raise SystemExit(f'net {name} not on the board')
    return found.value()[1]

# remove trunk zones of an earlier run (same name prefix), so the script can be re-applied
for zone in list(board.Zones()):
    if zone.GetZoneName().startswith('trunk_'): board.Remove(zone)
for item in list(board.GetTracks()):
    if isinstance(item, pcbnew.PCB_VIA) and item.GetNetname() in trunks['zones'] and item.IsLocked():
        board.Remove(item)

zone_count = 0
for net_name, per_layer in trunks['zones'].items():
    net = net_of(net_name)
    for layer_name, polygons in per_layer.items():
        for k, polygon in enumerate(polygons):
            zone = pcbnew.ZONE(board)
            zone.SetLayer(LAYER[layer_name])
            zone.SetNetCode(net.GetNetCode())
            zone.SetZoneName(f'trunk_{net_name}_{layer_name}_{k}')
            zone.SetAssignedPriority(TRUNK_PRIORITY)
            zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
            zone.SetMinThickness(mm(0.25))
            zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
            outline = zone.Outline()
            outline.NewOutline()
            for x, y in polygon['outline'][:-1]:
                outline.Append(mm(x), mm(y))
            for hole in polygon['holes']:
                outline.NewHole()
                for x, y in hole[:-1]:
                    outline.Append(mm(x), mm(y), 0, outline.HoleCount(0) - 1)
            board.Add(zone); zone_count += 1

via_count = 0
for array in trunks['via_arrays']:
    net = net_of(array['net'])
    n, pitch = array['count'], array['pitch']
    for a in range(n):
        for b in range(n):
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(mm(array['x'] + (a - (n - 1) / 2) * pitch), mm(array['y'] + (b - (n - 1) / 2) * pitch)))
            via.SetWidth(mm(array['via'])); via.SetDrill(mm(array['drill']))
            via.SetNetCode(net.GetNetCode()); via.SetLocked(True)
            board.Add(via); via_count += 1

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(destination_path, board)
print(f'zones {zone_count}, vias {via_count} ({len(trunks["via_arrays"])} arrays of 9), saved {destination_path}')

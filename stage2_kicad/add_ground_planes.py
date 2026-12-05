"""Add the inner-layer ground planes for the routing trial (KiCad 10 python).
In1.Cu: PGND plane over the primary side, SGND plane over the isolated secondary side,
6 mm apart under the barrier band.  Freerouting gets the planes through the DSN and
connects ground pins to them with vias instead of routing PGND/SGND as tracks.
Regions come from the floorplan JSON (third argument; default stage2_cpsat/place5_floorplan.json):
SGND under the secondary half of the barrier band and the secondary zone, below the PE zone;
PGND over everything else above / left of it, 6 mm away under the band centre line.
usage: <KiCad python> add_ground_planes.py in.kicad_pcb out.kicad_pcb [floorplan.json]"""
import sys, os, json, pcbnew
source_path, destination_path = sys.argv[1:3]
floorplan_path = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '../stage2_cpsat/place5_floorplan.json')
floorplan = json.load(open(floorplan_path)); zones = floorplan['zones_mm']
board = pcbnew.LoadBoard(source_path)
edge = board.GetBoardEdgesBoundingBox()
left, top = pcbnew.ToMM(edge.GetLeft()) + 1.0, pcbnew.ToMM(edge.GetTop()) + 1.0
right, bottom = pcbnew.ToMM(edge.GetRight()) - 1.0, pcbnew.ToMM(edge.GetBottom()) - 1.0
ISOLATION_GAP = 6.0
if floorplan.get('isolation'):
    # L-shaped isolation line (plan21, 12-05): SGND under the secondary corner, PGND everywhere else, 6 mm apart
    segments = floorplan['isolation']['segments']
    horizontal = next(s_['line'] for s_ in segments if s_['axis'] == 'h'); vertical = next(s_['line'] for s_ in segments if s_['axis'] == 'v')
    half = ISOLATION_GAP / 2
    planes = {
        'PGND': [(left, top), (right, top), (right, horizontal - half), (vertical - half, horizontal - half), (vertical - half, bottom), (left, bottom)],
        'SGND': [(vertical + half, horizontal + half), (right, horizontal + half), (right, bottom), (vertical + half, bottom)],
    }
else:
    planes = None
band = zones.get('Barrier_Straddle'); protective_earth = zones.get('PE_Terminals'); secondary = zones['Z6_IsolatedSecondary']
if planes is None:
    BAND_CENTRE = (band[0] + band[2]) / 2
    PRIMARY_CUT_Y = min(protective_earth[1], secondary[1], band[1]) - 2.0
    SECONDARY_TOP_Y = max(band[1], protective_earth[3] + 2.0) if protective_earth[0] >= BAND_CENTRE else band[1]
    primary_right = BAND_CENTRE - ISOLATION_GAP / 2
    secondary_left = BAND_CENTRE + ISOLATION_GAP / 2
    planes = {
        'PGND': [(left, top), (right, top), (right, PRIMARY_CUT_Y), (primary_right, PRIMARY_CUT_Y), (primary_right, bottom), (left, bottom)],
        'SGND': [(secondary_left, SECONDARY_TOP_Y), (right, SECONDARY_TOP_Y), (right, bottom), (secondary_left, bottom)],
    }
for net_name, corners in planes.items():
    net = board.FindNet(net_name)
    if net is None:
        raise ValueError('net not found: ' + net_name)
    zone = pcbnew.ZONE(board)
    zone.SetLayer(pcbnew.In1_Cu)
    zone.SetNetCode(net.GetNetCode())
    zone.SetZoneName('plane_' + net_name)
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    zone.SetMinThickness(pcbnew.FromMM(0.25))
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in corners:
        outline.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    board.Add(zone)
    print('plane', net_name, 'corners', corners)
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(destination_path, board)
print('saved', destination_path)

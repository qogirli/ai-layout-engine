"""Export the Specctra DSN and add the class-to-class clearance matrix (KiCad 10 python).
KiCad's exporter writes one clearance per class; Freerouting also reads
(class_class (classes A B) (rule (clearance X))) in the network section, which is how the
stage-1 clearance matrix (written by stage2c_rules.py) reaches the router.
usage: <KiCad python> stage2c_dsn.py board.kicad_pcb out.dsn"""
import sys, os, json, re, math
from pathlib import Path
import pcbnew

board_path, dsn_path = Path(sys.argv[1]), Path(sys.argv[2])
board = pcbnew.LoadBoard(str(board_path))
for net_name, expected in {'AC_L': 'Mains', 'PE': 'ProtectiveEarth', 'VBUS1': 'DirectCurrentBus', 'PGND': 'PGND',
                           '+5V': 'LogicRail', 'SGND': 'IsolatedSecondary', 'VISOUT': 'IsolatedSecondary'}.items():
    net = board.FindNet(net_name)
    if not net or net.GetNetClassName() != expected:
        raise ValueError(f'net class mismatch: {net_name} is {net.GetNetClassName() if net else None}, expected {expected}')
if not pcbnew.ExportSpecctraDSN(board, str(dsn_path)):
    raise RuntimeError('ExportSpecctraDSN failed')

text = dsn_path.read_text(encoding='utf-8')
units_per_mm = 1000 if re.search(r'\(unit um\)', text) else None
if units_per_mm is None:
    raise ValueError('expected (unit um) in the DSN')
dsn_classes = set(re.findall(r'^\s*\(class\s+("[^"]+"|\S+)', text, re.M))
def dsn_name(kicad_name):
    return 'kicad_default' if kicad_name == 'Default' else kicad_name
matrix = json.loads(board_path.with_suffix('.clearance_matrix.json').read_text(encoding='utf-8'))
rules, skipped = [], []
# In the DSN, pins with no net (T3 pins 9, 10 on the secondary side) fall into kicad_default, so a
# Default - IsolatedSecondary rule would fence T3's own secondary pins off; KiCad DRC still checks it.
DSN_SKIP = {('Default', 'IsolatedSecondary')}
# ISOLATION_RULE=1 (12-05, cp14 test: 13 of 15 DRC clearance errors were Default nets 1.4-5.9 mm from isolated-secondary copper): give the router the
# 6 mm rule against the Default class as well. The fence around T3's own pins is avoided by moving every no-net pad whose nearest pad on the same
# footprint is isolated-secondary into that class, as a one-pin pseudo net that exists only in the DSN (the board keeps its netlist).
iso_nc_pins = []
if os.environ.get('ISOLATION_RULE') == '1':
    DSN_SKIP = set()
    for footprint in board.Footprints():
        pads = list(footprint.Pads())
        for pad in pads:
            if pad.GetNetname(): continue
            others = [(math.hypot(pad.GetPosition().x - other.GetPosition().x, pad.GetPosition().y - other.GetPosition().y), other) for other in pads if other.GetNetname()]
            if others and min(others, key=lambda item: item[0])[1].GetNet().GetNetClassName() == 'IsolatedSecondary':
                iso_nc_pins.append(f'{footprint.GetReference()}-{pad.GetNumber()}')
    if iso_nc_pins:
        first_class = text.index('\n    (class ', text.index('(network'))
        text = text[:first_class] + ''.join(f'\n    (net "NC_{pin}"\n      (pins {pin})\n    )' for pin in iso_nc_pins) + text[first_class:]
        match = re.search(r'\n    \(class IsolatedSecondary ', text)
        if match: text = text[:match.end()] + ' '.join(f'"NC_{pin}"' for pin in iso_nc_pins) + ' ' + text[match.end():]
for a, b, value in matrix['pairs']:
    if (a, b) in DSN_SKIP or (b, a) in DSN_SKIP:
        continue
    name_a, name_b = dsn_name(a), dsn_name(b)
    if name_a not in dsn_classes or name_b not in dsn_classes:
        skipped.append((a, b)); continue
    rules.append(f'    (class_class (classes {name_a} {name_b}) (rule (clearance {round(value * units_per_mm)})))')
wiring = text.index('\n  (wiring')
network_end = text.rindex(')', 0, wiring)
text = text[:network_end] + '\n'.join(rules) + '\n  ' + text[network_end:]
# rule R2 (engineering rule, 12-05): mains, bus and PE copper only on the outer layers. The cp14 routing test let Freerouting lay 7 mm of PN on
# In2 (and short it to a via): the class may only use the outer layers -- Specctra (circuit (use_layer ...)); check_routing.py reports any violation.
# BUG fixed 12-06: the layer names in use_layer must be the DSN's own layer names. The exporter writes the user names of the board ("Top Layer",
# "Bottom Layer"), not F.Cu / B.Cu; with F.Cu B.Cu Freerouting found no allowed layer for these classes and laid NO track at all on the 15 mains / bus / PE
# nets (about 40 unrouted branch connections per board, "R2 ok" was true only because there was nothing to check).
layer_names = re.findall(r'\(layer\s+("[^"]+"|[^\s()]+)\s*\(type\s', text[:text.index('(boundary')])
if len(layer_names) < 2: raise ValueError('cannot read the layer names of the DSN')
OUTER_LAYERS = f'{layer_names[0]} {layer_names[-1]}'   # first and last copper layer of the stack
OUTER_ONLY = [c for c in os.environ.get('OUTER_ONLY_CLASSES', 'Mains,ProtectiveEarth,DirectCurrentBus').split(',') if c]
def matching_paren(s, start):
    depth = 0
    for index in range(start, len(s)):
        if s[index] == '(': depth += 1
        elif s[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')
restricted = []
for name in OUTER_ONLY:
    match = re.search(r'\(class\s+"?' + re.escape(name) + r'"?[\s\n]', text)
    if not match: continue
    block_end = matching_paren(text, match.start())
    block = text[match.start():block_end + 1]
    if '(use_layer' in block: continue
    circuit = block.find('(circuit')
    if circuit < 0:
        head_end = block.index('(', 1); new_block = block[:head_end] + f'(circuit (use_layer {OUTER_LAYERS}))\n      ' + block[head_end:]
    else:
        new_block = block[:circuit + len('(circuit')] + f'\n        (use_layer {OUTER_LAYERS})' + block[circuit + len('(circuit'):]
    text = text[:match.start()] + new_block + text[block_end + 1:]; restricted.append(name)
# Board-edge clearance (12-06): Freerouting keeps its copper only 0.40-0.44 mm from the board outline, the board rule is 0.5 mm (the 10:3 board had 7
# copper_edge_clearance errors along the bottom edge) and the router has no edge-clearance setting of its own. So it gets the outline moved inwards by
# EDGE_SHRINK_MM (default 0.15 mm, 0 = off); the KiCad board keeps its real outline. Needs shapely, the DSN stays as it is without it.
edge_shrink_mm = float(os.environ.get('EDGE_SHRINK_MM', '0.15'))
edge_note = 'off'
boundary_match = re.search(r'\(boundary\s*\(path\s+pcb\s+0\s+([^)]*)\)', text) if edge_shrink_mm > 0 else None
if boundary_match:
    try:
        from shapely.geometry import Polygon
        from shapely.geometry.polygon import orient
        numbers = [float(number) for number in boundary_match.group(1).split()]
        outline = Polygon(list(zip(numbers[0::2], numbers[1::2])))
        inner = outline.buffer(-edge_shrink_mm * units_per_mm)
        if inner.geom_type != 'Polygon' or inner.is_empty or not 0.9 < inner.area / outline.area < 1.0:
            raise ValueError(f'the shrunk outline is not one polygon of nearly the same size ({inner.geom_type}, area ratio {inner.area / outline.area:.3f})')
        inner = orient(inner, 1.0 if outline.exterior.is_ccw else -1.0)   # same direction as KiCad wrote it
        coordinates = ' '.join(f'{x:.1f} {y:.1f}' for x, y in inner.exterior.coords)
        text = text[:boundary_match.start(1)] + coordinates + text[boundary_match.end(1):]
        edge_note = f'{edge_shrink_mm} mm inwards, {len(inner.exterior.coords) - 1} points (was {len(outline.exterior.coords) - 1})'
    except Exception as error:   # no shapely, odd outline: keep the exported one
        edge_note = f'not done: {error}'
dsn_path.write_text(text, encoding='utf-8')
print('DSN exported', dsn_path, 'class_class rules', len(rules), 'skipped (class has no nets)', skipped, '| outer layers only:', OUTER_LAYERS, restricted, '| isolation rule pseudo nets:', iso_nc_pins, '| router outline shrink:', edge_note)

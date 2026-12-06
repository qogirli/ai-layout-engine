"""Export the Specctra DSN and add the class-to-class clearance matrix (KiCad 10 python).
KiCad's exporter writes one clearance per class; Freerouting also reads
(class_class (classes A B) (rule (clearance X))) in the network section, which is how the
stage-1 clearance matrix (written by stage2c_rules.py) reaches the router.
usage: <KiCad python> stage2c_dsn.py board.kicad_pcb out.dsn"""
import sys, os, json, re, math
from pathlib import Path
import pcbnew

def matching_paren(s, start):
    depth = 0
    for index in range(start, len(s)):
        if s[index] == '(': depth += 1
        elif s[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')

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
# Split classes (12-06, see SPLIT_CLASSES in stage2c_rules.py): nets of a class that get their own class in the DSN, with the clearance rows of the parent
# class except against the parent itself (R97 / R98: VBUS1 against $2N4299 1.75 mm apart on the pads, 2.5 mm rule -> 2.0 mm). KiCad keeps one class for them
# and gets the same value as a net rule in the .kicad_dru.
split_pairs, split_note, split_names = [], 'none', []
for split in matrix.get('split_classes', []):
    parent_match = re.search(r'\n    \(class ' + re.escape(split['parent']) + r'\s', text)
    if not parent_match: split_note = f"not done: class {split['parent']} not in the DSN"; continue
    block_start = text.index('(class', parent_match.start())
    block_end = matching_paren(text, block_start)
    block = text[block_start:block_end + 1]
    head_end = block.index('(', 1)   # first nested "(" = (circuit ...) / (rule ...)
    tokens = re.findall(r'"[^"]*"|[^\s()]+', block[1:head_end])[2:]   # skip "class" and the class name
    moved = [t for t in tokens if t.strip('"') in split['nets']]
    kept = [t for t in tokens if t.strip('"') not in split['nets']]
    if not moved or not kept: split_note = f"not done: nets {split['nets']} not found in class {split['parent']}"; continue
    body = block[head_end:]
    moved_body = body
    if split.get('track_width_mm'):   # own track width for the moved nets (R97 / R98: a 0.25 mm branch leaves the 1206 pad through the door a 0.6 mm one cannot use)
        moved_body = re.sub(r'\(width \d+\)', f"(width {int(round(split['track_width_mm'] * 1000))})", body, count=1)
    text = text[:block_start] + f"(class {split['parent']} " + ' '.join(kept) + '\n      ' + body + f"\n    (class {split['name']} " + ' '.join(moved) + '\n      ' + moved_body + text[block_end + 1:]
    for a, b, value in matrix['pairs']:
        if split['parent'] not in (a, b): continue
        other = b if a == split['parent'] else a
        split_pairs.append([split['parent'] if other == split['parent'] else other, split['name'], split['to_parent_mm'] if other == split['parent'] else value])
    split_names.append((split['name'], split['parent']))
    split_note = f"{len(moved)} net(s) in class {split['name']}, {split['to_parent_mm']} mm to {split['parent']}"
matrix['pairs'] = list(matrix['pairs']) + split_pairs
dsn_classes |= {name for name, parent in split_names}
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
OUTER_ONLY += [name for name, parent in split_names if parent in OUTER_ONLY]
# a class derived from an outer-layers-only class (stage2c_rules.py, NET_CLASSES) follows it, unless the net-class file lets it use the inner signal layer
OUTER_ONLY += [name for name, parent in matrix.get('class_parent', {}).items() if parent in OUTER_ONLY and name not in matrix.get('inner_layer_classes', []) and name not in OUTER_ONLY]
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
# Trunk pours as obstacles (12-06). Freerouting reads a DSN (plane ...) as a conduction area that is NOT an obstacle for the other nets (Structure.java:
# insert_conduction_area(..., is_obstacle = false)): in the 12-06 route runs 100-200 foreign track pieces and vias lay inside the pours, and the zone
# filler then cut the pours to pieces (PI islands, peaks of 20-30 A/mm). So every trunk zone (name trunk_*) becomes a keepout on its own layer as well, which
# blocks the tracks and vias of every net. The keepout is pulled inwards by POUR_KEEPOUT_INSET_MM (default 0.8 mm; -1 = off): a branch track of the pour's own
# net (0.6 - 1.0 mm wide) still reaches the rim of the plane, which stays in the DSN, so the pads inside the pour keep counting as connected. The keepout
# has the default clearance class (kicad_default), which carries the 6 mm rule against the isolated secondary. Only counts are printed (public Action
# log); the pads of other nets whose centre lies inside a keepout (they cannot be routed out any more) go to keepout_report.json beside the DSN.
inset_mm = float(os.environ.get('POUR_KEEPOUT_INSET_MM', '0.8'))
# POUR_HALO=1 (12-06): keep foreign copper out of the clearance halo of mains / bus pours as well (pour_halo.py): the zone filler keeps the matrix clearance (3 mm /
# 2.5 mm against low-voltage nets) from foreign copper and cuts a bay into the pour for every track or via closer than that, but the router only kept 0.2 mm from the
# keepout 0.8 mm inside the pour. The halo of a pour = rule clearance against the LowVoltageSignal class (Mains 3.0, bus 2.5, PE / PGND / shunt: none) minus the
# router's default clearance 0.2 mm; the pour's own branch pads and foreign pads inside the halo get doors.
halo_on = os.environ.get('POUR_HALO') == '1'
halo_rule = {}
for a, b, value in matrix['pairs']:
    if 'LowVoltageSignal' in (a, b) and a != b:
        other = a if b == 'LowVoltageSignal' else b
        halo_rule[other] = max(halo_rule.get(other, 0.0), value)
# POUR_GUARD=1 (12-06, pour_guard.py): the edge of the filled copper of every trunk pour becomes a thin fixed wire of the pour's net, so that the router keeps the
# class clearance from the pour (the keepout has no net: foreign tracks and vias ended 0 - 0.85 mm from the pour outline and the filler then cut 2.5 mm out of the
# pour around them). With the guard the keepout follows the filled copper too (pulled inwards by the same inset), not the planned outline: where the filler
# has already pulled the pour back from a pad of another net, that pad keeps its way out.
guard_on = os.environ.get('POUR_GUARD') == '1'
guard_note, guard_wires, guard_fills = 'off', [], {}
if guard_on:
    try:
        import pour_guard
        net_token = {token.strip('"'): token for token in re.findall(r'\(net\s+("[^"]+"|[^\s()]+)\s*\(pins', text[text.index('(network'):])}
        guard_wires, guard_fills, guard_report = pour_guard.dsn_wires(board_path.read_text(encoding='utf-8'), {'F.Cu': layer_names[0], 'B.Cu': layer_names[-1]}, net_token, units_per_mm)
        guard_note = ', '.join(f'{key} {value}' for key, value in guard_report.items())
    except Exception as error:   # no shapely, odd fill: the DSN keeps the keepouts only
        guard_note = f'not done: {type(error).__name__}'; guard_wires, guard_fills = [], {}
keepout_note = 'off'
if inset_mm >= 0:
    try:
        from shapely.geometry import Polygon, Point, box as shapely_box
        from pour_halo import halo_keepout
        board_text = board_path.read_text(encoding='utf-8')
        pads_on_layer, board_area, halo_pours, halo_doors, halo_failed = {}, None, 0, 0, []
        if halo_on:
            for footprint in board.Footprints():
                for pad in footprint.Pads():
                    if not pad.GetNetname(): continue
                    extent = pad.GetBoundingBox()
                    shape = shapely_box(extent.GetX() / 1e6, extent.GetY() / 1e6, extent.GetRight() / 1e6, extent.GetBottom() / 1e6)
                    for layer_name in ('F.Cu', 'B.Cu'):
                        if pad.IsOnLayer(board.GetLayerID(layer_name)): pads_on_layer.setdefault(layer_name, []).append((pad.GetNetname(), shape))
            outline_match = re.search(r'\(boundary\s*\(path\s+pcb\s+0\s+([^)]*)\)', text)
            if outline_match:
                numbers = [float(number) for number in outline_match.group(1).split()]
                board_area = Polygon([(x / units_per_mm, -y / units_per_mm) for x, y in zip(numbers[0::2], numbers[1::2])])   # DSN y runs upwards
                if not board_area.is_valid: board_area = board_area.buffer(0)
        copper_layer_names = {'F.Cu': layer_names[0], 'B.Cu': layer_names[-1]}
        keepouts, pour_count, several_outlines, tiny_parts, blocked_pads = [], 0, 0, 0, []
        keepout_area = 0.0
        def ring_text(ring):   # DSN: micrometres, y upwards (the KiCad board has y downwards); a polygon is closed implicitly
            return ' '.join(f'{x * 1000:.1f} {-y * 1000:.1f}' for x, y in list(ring.coords)[:-1])
        for zone_match in re.finditer(r'\n\t\(zone\n(.*?)\n\t\)(?=\n)', board_text, re.S):
            body = zone_match.group(1)
            name_match, layer_match = re.search(r'\(name "([^"]*)"\)', body), re.search(r'\(layer "([^"]+)"\)', body)
            net_match = re.search(r'\(net "([^"]*)"\)', body)
            if not (name_match and layer_match and net_match) or not name_match.group(1).startswith('trunk_') or layer_match.group(1) not in copper_layer_names: continue
            outline_starts = [m.start() for m in re.finditer(r'\(polygon\b', body)]
            if len(outline_starts) != 1:
                several_outlines += 1; continue   # a zone with holes / several outlines is not written by apply_trunks.py; leave it as a plane only
            outline_text = body[outline_starts[0]:matching_paren(body, outline_starts[0]) + 1]
            points = [(float(a), float(b)) for a, b in re.findall(r'\(xy ([\d.\-]+) ([\d.\-]+)\)', outline_text)]
            pour = Polygon(points)
            if not pour.is_valid: pour = pour.buffer(0)
            filled = guard_fills.get((name_match.group(1), layer_match.group(1)))
            if filled:   # guard on: the keepout follows the copper the filler left, not the planned outline
                from shapely.ops import unary_union
                pour = unary_union(filled)
            pour_class = board.FindNet(net_match.group(1)).GetNetClassName()
            halo_mm = halo_rule.get(pour_class, 0.0) if halo_on else 0.0
            if halo_mm > 0.2 + 1e-6:
                layer_pads = pads_on_layer.get(layer_match.group(1), [])
                own_pads = [shape for net_of_pad, shape in layer_pads if net_of_pad == net_match.group(1)]
                foreign_pads = [shape for net_of_pad, shape in layer_pads if net_of_pad != net_match.group(1)]
                try:
                    inner, halo_report = halo_keepout(pour, halo_mm - 0.2, inset_mm, own_pads, foreign_pads, board_area)
                    inner = inner.simplify(0.02)
                    halo_pours += 1; halo_doors += halo_report['own_doors'] + halo_report['foreign_doors']
                except Exception as halo_error:   # one odd pour keeps the plain inset keepout; the type of the error goes to the log, not its text
                    inner = pour.buffer(-inset_mm).simplify(0.02); halo_failed.append(type(halo_error).__name__)
            else:
                inner = pour.buffer(-inset_mm).simplify(0.02)
            parts = [inner] if inner.geom_type == 'Polygon' else list(getattr(inner, 'geoms', []))
            pour_count += 1
            layer_token = copper_layer_names[layer_match.group(1)]   # as the DSN writes it: layer_names keep their quotes ("Top Layer"); a second pair of quotes made Freerouting skip every keepout (run 47617100859)
            if layer_token not in layer_names: raise ValueError(f'layer token {layer_token} is not one of the DSN layers {layer_names}')
            for part in parts:
                if part.geom_type != 'Polygon' or part.area < 0.5:
                    tiny_parts += 1; continue
                holes = ''.join(f'\n      (window (polygon {layer_token} 0  {ring_text(hole)}))' for hole in part.interiors)
                keepouts.append(f'    (keepout "pour_{len(keepouts)}"\n      (polygon {layer_token} 0  {ring_text(part.exterior)}){holes}\n    )')
                keepout_area += part.area
                layer_id = board.GetLayerID(layer_match.group(1))
                for footprint in board.Footprints():
                    for pad in footprint.Pads():
                        if pad.GetNetname() == net_match.group(1) or not pad.IsOnLayer(layer_id): continue
                        position = pad.GetPosition()
                        if part.contains(Point(position.x / 1e6, position.y / 1e6)):
                            blocked_pads.append({'pad': f'{footprint.GetReference()}-{pad.GetNumber()}', 'net': pad.GetNetname(), 'pour': name_match.group(1)})
        if keepouts:
            boundary_start = text.index('(boundary')
            boundary_end = matching_paren(text, boundary_start)
            text = text[:boundary_end + 1] + '\n' + '\n'.join(keepouts) + text[boundary_end + 1:]
        dsn_path.with_name('keepout_report.json').write_text(json.dumps({'inset_mm': inset_mm, 'halo': halo_on, 'halo_pours': halo_pours, 'halo_doors': halo_doors, 'keepouts': len(keepouts), 'area_mm2': round(keepout_area, 1), 'pads_of_other_nets_inside': blocked_pads}, indent=1), encoding='utf-8')
        keepout_note = f'{len(keepouts)} keepouts from {pour_count} pours (inset {inset_mm} mm, {keepout_area:.0f} mm2, {tiny_parts} thin parts dropped, {several_outlines} zones left as planes), {len(blocked_pads)} pads of other nets with the centre inside' + (f'; halo on {halo_pours} pours with {halo_doors} doors, {len(halo_failed)} pours fell back to the inset keepout {sorted(set(halo_failed))}' if halo_on else '')
    except Exception as error:   # no shapely, odd zone: the DSN keeps the planes only
        keepout_note = f'not done: {error}'
# SMD_VIA_KEEPOUT_MM (env; empty = off; 12-06 layout review): no via on or right beside an SMD pad. A plain via in or at a pad pulls the solder into its hole
# during reflow (a classic assembly defect), and the routed board had 97 of 422 vias touching an SMD pad of their own net and 109 more closer than 0.2 mm,
# although KiCad writes (attach off) for the via padstacks. Every SMD pad gets a via keepout = its bounding box grown by this value; the router adds the default
# clearance, so the via ends about 0.2 mm from the pad and is joined to it by a short track. A keepout has the default clearance class: pads of a class with a
# row against Default in the matrix (isolated side 6 mm, protective earth) get none, their own vias would be fenced off.
via_keepout_note = 'off'
if os.environ.get('SMD_VIA_KEEPOUT_MM'):
    try:
        grow = float(os.environ['SMD_VIA_KEEPOUT_MM']) * 1e6
        fenced = {a if b == 'Default' else b for a, b, value in matrix['pairs'] if 'Default' in (a, b) and a != b}
        via_keepouts = []
        for footprint in board.Footprints():
            for pad in footprint.Pads():
                if pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD or not pad.GetNetname() or pad.GetNet().GetNetClassName() in fenced: continue
                extent = pad.GetBoundingBox()
                for layer_name, token in (('F.Cu', layer_names[0]), ('B.Cu', layer_names[-1])):
                    if not pad.IsOnLayer(board.GetLayerID(layer_name)): continue
                    x1, x2 = (extent.GetX() - grow) / 1e6 * units_per_mm, (extent.GetRight() + grow) / 1e6 * units_per_mm
                    y1, y2 = -(extent.GetBottom() + grow) / 1e6 * units_per_mm, -(extent.GetY() - grow) / 1e6 * units_per_mm   # DSN y runs upwards
                    via_keepouts.append(f'    (via_keepout "smd_{len(via_keepouts)}" (rect {token} {x1:.1f} {y1:.1f} {x2:.1f} {y2:.1f}))')
        if via_keepouts:
            boundary_start = text.index('(boundary'); boundary_end = matching_paren(text, boundary_start)
            text = text[:boundary_end + 1] + '\n' + '\n'.join(via_keepouts) + text[boundary_end + 1:]
        via_keepout_note = f'{len(via_keepouts)} SMD pads'
    except Exception as error:
        via_keepout_note = f'not done: {type(error).__name__}'
if guard_wires:
    wiring_start = text.index('\n  (wiring') + len('\n  (wiring')
    text = text[:wiring_start] + '\n' + '\n'.join(guard_wires) + text[wiring_start:]
dsn_path.write_text(text, encoding='utf-8')
print('DSN exported', dsn_path, 'class_class rules', len(rules), 'skipped (class has no nets)', skipped, '| outer layers only:', OUTER_LAYERS, restricted, '| isolation rule pseudo nets:', iso_nc_pins, '| router outline shrink:', edge_note, '| split classes:', split_note, '| pour keepouts:', keepout_note, '| pour guard wires:', guard_note, '| via keepouts:', via_keepout_note)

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
# In2 (and short it to a via): the class may only use F.Cu / B.Cu -- Specctra (circuit (use_layer ...)); check_routing.py reports any violation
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
        head_end = block.index('(', 1); new_block = block[:head_end] + '(circuit (use_layer F.Cu B.Cu))\n      ' + block[head_end:]
    else:
        new_block = block[:circuit + len('(circuit')] + '\n        (use_layer F.Cu B.Cu)' + block[circuit + len('(circuit'):]
    text = text[:match.start()] + new_block + text[block_end + 1:]; restricted.append(name)
dsn_path.write_text(text, encoding='utf-8')
print('DSN exported', dsn_path, 'class_class rules', len(rules), 'skipped (class has no nets)', skipped, '| outer layers only:', restricted, '| isolation rule pseudo nets:', iso_nc_pins)
